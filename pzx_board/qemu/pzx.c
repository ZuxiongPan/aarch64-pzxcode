#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "qemu/notify.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "hw/boards.h"
#include "hw/qdev-clock.h"
#include "hw/arm/boot.h"
#include "hw/sd/sd.h"
#include "hw/char/pl011.h"
#include "hw/ssi/ssi.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "target/arm/cpu.h"
#include "hw/arm/bsa.h"
#include "system/runstate.h"
#include "system/system.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "hw/arm/machines-qom.h"
#include "hw/intc/arm_gicv3.h"
#include "hw/intc/arm_gicv3_common.h"
#include "net/net.h"

/************************************************************
--------------------- Sysctl Device -------------------------
************************************************************/
#define TYPE_PZX_SYSCTL "pzx-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(PzxSysctlState, PZX_SYSCTL)

struct PzxSysctlState {
    SysBusDevice parent;
    MemoryRegion iomem;
};

static uint64_t pzx_sysctl_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0xffffffffffffffff;
}

static void pzx_sysctl_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    switch (addr)
    {
        case 0x0:
            // whatever value is written to this register, we just reset the system
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
            break;
        default:
            break;
    }

    return ;
}

static const MemoryRegionOps pzx_sysctl_ops = {
    .read = pzx_sysctl_read,
    .write = pzx_sysctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void pzx_sysctl_init(Object *obj)
{
    PzxSysctlState *state = PZX_SYSCTL(obj);
    SysBusDevice *dev = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&state->iomem, obj, &pzx_sysctl_ops,
            state, TYPE_PZX_SYSCTL, 0x1000);
    sysbus_init_mmio(dev, &state->iomem);
}

static const TypeInfo pzx_sysctl_type_info = {
    .name = TYPE_PZX_SYSCTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PzxSysctlState),
    .instance_init = pzx_sysctl_init,
};

/************************************************************
----------------- Spi-Controller Device ---------------------
************************************************************/
#define PZX_SPI_FIFO_SIZE      16
#define PZX_SPI_NUM_CS          4
#define PZX_SPI_DUMMY_BYTE      0xFFu
#define PZX_SPI_PERIPH_ID_VAL   0x505A5801u
#define PZX_SPI_VERSION_VAL     0x00010000u

/* Register offsets */
#define PZX_SPI_REG_CTRL          0x000
#define PZX_SPI_REG_STATUS        0x004
#define PZX_SPI_REG_CLKDIV        0x008
#define PZX_SPI_REG_CS_CTRL       0x00C
#define PZX_SPI_REG_TXDATA        0x010
#define PZX_SPI_REG_RXDATA        0x014
#define PZX_SPI_REG_FIFO_CTRL     0x018
#define PZX_SPI_REG_FIFO_LEVEL    0x01C
#define PZX_SPI_REG_INT_STATUS    0x020
#define PZX_SPI_REG_INT_ENABLE    0x024
#define PZX_SPI_REG_INT_THRESHOLD 0x028
#define PZX_SPI_REG_TRANS_LEN     0x02C
#define PZX_SPI_REG_TRANS_CTRL    0x030
#define PZX_SPI_REG_TRANS_COUNT   0x034
#define PZX_SPI_REG_DMA_CTRL      0x038
#define PZX_SPI_REG_DMA_STATUS    0x03C
#define PZX_SPI_REG_PERIPH_ID     0xFE0
#define PZX_SPI_REG_VERSION       0xFE4

#define PZX_SPI_CTRL_ENABLE     (1u << 0)
#define PZX_SPI_CTRL_ENFIFO     (1u << 1)    
// Clock Polarity: 0-SCLK idle in low level, 1-SCLK idle in high level
#define PZX_SPI_CTRL_CPOL       (1u << 8)
// Clock Phase: 0-collect data at first edge, change data at second edge
//              1-change data at first edge, collect data at second edge
#define PZX_SPI_CTRL_CPHA       (1u << 9)
#define PZX_SPI_CTRL_INITIAL    (PZX_SPI_CTRL_ENABLE | PZX_SPI_CTRL_ENFIFO | \
                                PZX_SPI_CTRL_CPOL | PZX_SPI_CTRL_CPHA)
#define PZX_SPI_CTRL_TXFIFO_CLR (1u << 10)
#define PZX_SPI_CTRL_RXFIFO_CLR (1u << 11)

/* CS_CTRL bits: CS_LEVEL is logical select state (1 = selected) */
#define PZX_SPI_CS_ENABLE       (1u << 0)
#define PZX_SPI_CS_POLARITY     (1u << 1)
#define PZX_SPI_CS_SELECT_SHIFT 2
#define PZX_SPI_CS_SELECT_MASK  0x3u
#define PZX_SPI_CS_LEVEL        (1u << 4)
#define PZX_SPI_CS_CTRL_MASK    0x1Fu

/* TRANS_CTRL bits (self-clearing, read back 0) */
#define PZX_SPI_TRANS_START     (1u << 0)
#define PZX_SPI_TRANS_ABORT     (1u << 1)

typedef struct PzxSpiState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    SSIBus *ssi;

    uint32_t ctrl;
    uint32_t clkdiv;
    uint32_t cs_ctrl;
    uint8_t tx_fifo[PZX_SPI_FIFO_SIZE];
    uint8_t rx_fifo[PZX_SPI_FIFO_SIZE];
    uint32_t tx_fifo_head;
    uint32_t tx_fifo_len;
    uint32_t rx_fifo_head;
    uint32_t rx_fifo_len;

    uint32_t trans_len;
    uint32_t trans_count;
} PzxSpiState;

#define TYPE_PZX_SPI "pzx-spi"
OBJECT_DECLARE_SIMPLE_TYPE(PzxSpiState, PZX_SPI)

static bool pzx_spi_tx_push(PzxSpiState *s, uint8_t val)
{
    if (s->tx_fifo_len >= PZX_SPI_FIFO_DEPTH)
    {
        return false;
    }
    s->tx_fifo[s->tx_fifo_head] = val;
    s->tx_fifo_head = (s->tx_fifo_head + 1) % PZX_SPI_FIFO_DEPTH;
    s->tx_fifo_len++;
    return true;
}

static uint8_t pzx_spi_tx_pop(PzxSpiState *s)
{
    uint8_t val = s->tx_fifo[s->tx_fifo_tail];

    s->tx_fifo_tail = (s->tx_fifo_tail + 1) % PZX_SPI_FIFO_DEPTH;
    s->tx_fifo_len--;
    return val;
}

static void pzx_spi_rx_push(PzxSpiState *s, uint8_t val)
{
    s->rx_fifo[s->rx_fifo_head] = val;
    s->rx_fifo_head = (s->rx_fifo_head + 1) % PZX_SPI_FIFO_DEPTH;
    s->rx_fifo_len++;
}

static bool pzx_spi_rx_pop(PzxSpiState *s, uint8_t *val)
{
    if (s->rx_fifo_len == 0)
    {
        return false;
    }
    *val = s->rx_fifo[s->rx_fifo_tail];
    s->rx_fifo_tail = (s->rx_fifo_tail + 1) % PZX_SPI_FIFO_DEPTH;
    s->rx_fifo_len--;
    return true;
}

/* Drive physical CS lines: only CS_SELECT is driven to the selected level. */
static void pzx_spi_drive_cs(PzxSpiState *s)
{
    uint32_t sel = (s->cs_ctrl >> PZX_SPI_CS_SELECT_SHIFT) & PZX_SPI_CS_SELECT_MASK;
    bool pol_high = !!(s->cs_ctrl & PZX_SPI_CS_POLARITY);
    bool selected = !!(s->cs_ctrl & PZX_SPI_CS_ENABLE) && !!(s->cs_ctrl & PZX_SPI_CS_LEVEL);
    uint32_t i;

    if (!s->ssi)
    {
        return;
    }

    for (i = 0; i < PZX_SPI_NUM_CS; i++)
    {
        DeviceState *slave = ssi_get_cs(s->ssi, i);
        bool active;
        int phys_level;

        if (!slave || !object_property_find(OBJECT(slave), SSI_GPIO_CS "[0]"))
        {
            continue;
        }

        active = (i == sel) && selected;
        phys_level = active ? (pol_high ? 1 : 0) : (pol_high ? 0 : 1);
        qemu_set_irq(qdev_get_gpio_in_named(slave, SSI_GPIO_CS, 0), phys_level);
    }
}

/* Synchronous transfer engine, called from MMIO read/write callbacks.
 * Stops when done or when RX FIFO is full / disabled. If TX FIFO runs dry,
 * clocks out 0xFF dummy bytes so pure RX-only reads can proceed. */
static void pzx_spi_engine_run(PzxSpiState *s)
{
    while (s->busy)
    {
        uint8_t tx;
        uint8_t rx;

        if (s->trans_count >= s->trans_len)
        {
            s->busy = false;
            s->trans_done = true;
            break;
        }

        if (!(s->fifo_ctrl & PZX_SPI_FIFO_ENABLE) ||
            s->rx_fifo_len >= PZX_SPI_FIFO_DEPTH)
        {
            break;
        }

        tx = (s->tx_fifo_len > 0) ? pzx_spi_tx_pop(s) : PZX_SPI_DUMMY_BYTE;
        rx = (uint8_t)(ssi_transfer(s->ssi, tx) & 0xFFu);
        pzx_spi_rx_push(s, rx);
        s->trans_count++;
    }
}

static uint32_t pzx_spi_get_status(PzxSpiState *s)
{
    uint32_t st = 0;

    if (s->busy)
    {
        st |= 1u << 0;                  /* BUSY */
    }
    if (s->tx_fifo_len == 0)
    {
        st |= 1u << 1;                  /* TX_EMPTY */
    }
    if (s->tx_fifo_len >= PZX_SPI_FIFO_DEPTH)
    {
        st |= 1u << 2;                  /* TX_FULL */
    }
    if (s->rx_fifo_len == 0)
    {
        st |= 1u << 3;                  /* RX_EMPTY */
    }
    if (s->rx_fifo_len >= PZX_SPI_FIFO_DEPTH)
    {
        st |= 1u << 4;                  /* RX_FULL */
    }
    if (s->tx_fifo_len < PZX_SPI_FIFO_DEPTH)
    {
        st |= 1u << 5;                  /* TX_READY */
    }
    if (s->rx_fifo_len > 0)
    {
        st |= 1u << 6;                  /* RX_READY */
    }
    if (s->trans_done)
    {
        st |= 1u << 7;                  /* TRANS_DONE */
    }
    return st;
}

static uint64_t pzx_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    PzxSpiState *s = opaque;
    uint64_t val = 0;

    switch (addr)
    {
        case PZX_SPI_REG_CTRL:
            val = s->ctrl;
            break;
        case PZX_SPI_REG_STATUS:
            val = pzx_spi_get_status(s);
            break;
        case PZX_SPI_REG_CLKDIV:
            val = s->clkdiv;
            break;
        case PZX_SPI_REG_CS_CTRL:
            val = s->cs_ctrl;
            break;
        case PZX_SPI_REG_RXDATA:
        {
            uint8_t byte = 0;

            if (pzx_spi_rx_pop(s, &byte))
            {
                val = byte;
                pzx_spi_engine_run(s);  /* free RX slot: resume paused transfer */
            }
            break;
        }
        case PZX_SPI_REG_FIFO_CTRL:
            val = s->fifo_ctrl;
            break;
        case PZX_SPI_REG_FIFO_LEVEL:
            val = (s->tx_fifo_len & 0x1Fu) | ((s->rx_fifo_len & 0x1Fu) << 8);
            break;
        case PZX_SPI_REG_TRANS_LEN:
            val = s->trans_len;
            break;
        case PZX_SPI_REG_TRANS_COUNT:
            val = s->trans_count;
            break;
        case PZX_SPI_REG_PERIPH_ID:
            val = PZX_SPI_PERIPH_ID_VAL;
            break;
        case PZX_SPI_REG_VERSION:
            val = PZX_SPI_VERSION_VAL;
            break;

        /* Interrupt / DMA / TRANS_CTRL are reserved or self-clearing: read 0 */
        case PZX_SPI_REG_INT_STATUS:
        case PZX_SPI_REG_INT_ENABLE:
        case PZX_SPI_REG_INT_THRESHOLD:
        case PZX_SPI_REG_DMA_CTRL:
        case PZX_SPI_REG_DMA_STATUS:
        case PZX_SPI_REG_TRANS_CTRL:
            val = 0;
            break;

        default:
            qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: invalid read at offset 0x%" PRIx64 "\n", (uint64_t)addr);
            val = 0;
            break;
    }

    return val;
}

static void pzx_spi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    PzxSpiState *s = opaque;
    uint32_t v = (uint32_t)value;

    switch (addr)
    {
        case PZX_SPI_REG_CTRL:
            s->ctrl = (v & PZX_SPI_CTRL_RW_MASK) | PZX_SPI_CTRL_MASTER;
            break;

        case PZX_SPI_REG_CLKDIV:
            s->clkdiv = v & 0xFFFFu;
            break;

        case PZX_SPI_REG_CS_CTRL:
            s->cs_ctrl = v & PZX_SPI_CS_CTRL_MASK;
            pzx_spi_drive_cs(s);
            break;

        case PZX_SPI_REG_TXDATA:
            if (!pzx_spi_tx_push(s, (uint8_t)(v & 0xFFu)))
            {
                qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: TXDATA write while TX FIFO full (dropped)\n");
            }
            pzx_spi_engine_run(s);
            break;

        case PZX_SPI_REG_FIFO_CTRL:
            if (v & PZX_SPI_FIFO_TX_CLEAR)
            {
                s->tx_fifo_head = s->tx_fifo_tail = s->tx_fifo_len = 0;
            }
            if (v & PZX_SPI_FIFO_RX_CLEAR)
            {
                s->rx_fifo_head = s->rx_fifo_tail = s->rx_fifo_len = 0;
            }
            s->fifo_ctrl = (v & PZX_SPI_FIFO_ENABLE) ? PZX_SPI_FIFO_ENABLE : 0;
            pzx_spi_engine_run(s);
            break;

        case PZX_SPI_REG_TRANS_LEN:
            s->trans_len = v & 0xFFFFu;
            break;

        case PZX_SPI_REG_TRANS_CTRL:
            if (v & PZX_SPI_TRANS_ABORT)
            {
                s->busy = false;
                break;
            }
            if (v & PZX_SPI_TRANS_START)
            {
                if (!s->busy && (s->ctrl & PZX_SPI_CTRL_ENABLE) &&
                    s->trans_len > 0 && (s->fifo_ctrl & PZX_SPI_FIFO_ENABLE))
                {
                    s->trans_count = 0;
                    s->trans_done = false;
                    s->busy = true;
                    pzx_spi_engine_run(s);
                }
            }
            break;

        /* Interrupt / DMA registers are not implemented: ignore writes */
        case PZX_SPI_REG_INT_STATUS:
        case PZX_SPI_REG_INT_ENABLE:
        case PZX_SPI_REG_INT_THRESHOLD:
        case PZX_SPI_REG_DMA_CTRL:
        case PZX_SPI_REG_DMA_STATUS:
            break;

        default:
            qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: invalid write at offset 0x%" PRIx64 " (val 0x%" PRIx64 ")\n",
                          (uint64_t)addr, (uint64_t)value);
            break;
    }
}

static const MemoryRegionOps pzx_spi_ops = {
    .read = pzx_spi_read,
    .write = pzx_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

static void pzx_spi_reset(DeviceState *dev)
{
    PzxSpiState *s = PZX_SPI(dev);

    s->ctrl = PZX_SPI_CTRL_INITIAL;
    s->clkdiv = 0;
    s->cs_ctrl = 0;
    s->fifo_ctrl = PZX_SPI_FIFO_CTRL_RESET;

    memset(s->tx_fifo, 0, sizeof(s->tx_fifo));
    memset(s->rx_fifo, 0, sizeof(s->rx_fifo));
    s->tx_fifo_head = s->tx_fifo_tail = s->tx_fifo_len = 0;
    s->rx_fifo_head = s->rx_fifo_tail = s->rx_fifo_len = 0;

    s->trans_len = 0;
    s->trans_count = 0;

    pzx_spi_drive_cs(s);
}

static void pzx_spi_init(Object *obj)
{
    PzxSpiState *s = PZX_SPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &pzx_spi_ops,
            s, TYPE_PZX_SPI, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);

    s->ssi = ssi_create_bus(DEVICE(obj), "ssi");
    pzx_spi_reset(DEVICE(obj));
}

static void pzx_spi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, pzx_spi_reset);
}

static const TypeInfo pzx_spi_type_info = {
    .name = TYPE_PZX_SPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PzxSpiState),
    .instance_init = pzx_spi_init,
    .class_init = pzx_spi_class_init,
};

/************************************************************
-------------------- Interaction code -----------------------
************************************************************/
enum {
    BTN_ENTER = 0,
    BTN_ESCAPE,
    BTN_MAX,
};

typedef struct {
    qemu_irq gpio[BTN_MAX];
    uint32_t pressed;   // bit mask
    QEMUTimer *timer;
} btn_info;

static btn_info btns = { 0 };

static void pzx_btn_release_cb(void *opaque)
{
    (void)opaque;

    if (btns.pressed == 0)
    {
        return ;
    }

    btns.pressed = 0;
    for (int i = 0; i < BTN_MAX; i++)
    {
        qemu_set_irq(btns.gpio[i], 1);
    }
}

static void pzx_set_btn_press_ms(Object *obj, const char *val, Error **errp)
{
    //val format: mask@duration
    (void)obj;
    unsigned int mask;
    unsigned int duration;

    if (btns.pressed || !btns.timer)
    {
        error_setg(errp, "pzx: button is pressing or timer is not initialized");
        return ;
    }

    if (val == NULL)
    {
        error_setg(errp, "pzx: invalid button command");
        return ;
    }

    int ret = sscanf(val, "%u@%u", &mask, &duration);
    if (ret != 2 || duration < 10 || duration > 10000)
    {
        error_setg(errp, "pzx: invalid button command");
        return ;
    }

    timer_del(btns.timer);
    btns.pressed = mask;
    for (int i = 0; i < BTN_MAX; i++)
    {
        int level = (mask & (1 << i)) ? 0x0 : 0x1;
        qemu_set_irq(btns.gpio[i], level);
    }
    timer_mod(btns.timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + duration);
}

/************************************************************
---------------------- Machine code -------------------------
************************************************************/
#define MAX_CPUS 4
extern const unsigned char bootcode[];
extern const int bootcode_size;

enum {
    ID_MROM = 0,
    ID_SRAM,
    ID_UART0,
    ID_UART1,
    ID_SD,
    ID_SYSCTL,
    ID_VIRTIO_NET,
    ID_GPIO,
    ID_SPI0,
    ID_GIC_DIST,
    ID_GIC_REDIST,
    ID_DRAM,
};

#define IRQ_GPIO 0
#define IRQ_VIRTIO_NET 1
#define IRQ_SD 2
#define IRQ_SPI0 3
#define IRQ_UART0 16
#define IRQ_UART1 17

static const MemMapEntry pzx_memmap[] = {
    [ID_MROM] = { 0x00000000, 0x00080000 },
    [ID_SRAM] = { 0x00100000, 0x00200000 },
    [ID_UART0] = { 0x00400000, 0x00001000 },
    [ID_UART1] = { 0x00401000, 0x00001000 },
    [ID_SD] = { 0x00500000, 0x0001000 },
    [ID_SYSCTL] = { 0x00600000, 0x00001000 },
    [ID_VIRTIO_NET] = { 0x00700000, 0x00000200 },
    [ID_GPIO] = { 0x00800000, 0x00001000 },
    [ID_SPI0] = { 0x00900000, 0x00001000 },
    [ID_GIC_DIST] = { 0x01000000, 0x00010000 },
    [ID_GIC_REDIST] = { 0x01040000, 0x00080000 },
    [ID_DRAM] = { 0x80000000, 0x08000000 },
};

#define TYPE_PZX_MACHINE MACHINE_TYPE_NAME("pzx")
OBJECT_DECLARE_SIMPLE_TYPE(PzxMachineState, PZX_MACHINE)

struct PzxMachineState {
    MachineState parent;

    ARMCPU *cpu[MAX_CPUS];
    DeviceState *gic;
    Clock *refclk24m;
    MemoryRegion mrom;  // store bootcode
    MemoryRegion sram;
    MemoryRegion dram;
};

static void pzx_machine_init(MachineState *machine)
{
    PzxMachineState *state = PZX_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    int i = 0;

    while (i < machine->smp.cpus)
    {
        Object *cpuobj = object_new(ARM_CPU_TYPE_NAME("cortex-a53"));
        object_property_set_int(cpuobj, "mp-affinity", i, &error_fatal);
        object_property_set_bool(cpuobj, "start-powered-off", i != 0, &error_fatal);
        object_property_set_int(cpuobj, "psci-conduit", QEMU_PSCI_CONDUIT_SMC, &error_fatal);
        CPU(cpuobj)->cpu_index = i;
        state->cpu[i] = ARM_CPU(cpuobj);
        qdev_realize(DEVICE(state->cpu[i]), NULL, &error_fatal);
        i++;
    }

    memory_region_init_rom(&state->mrom, NULL, "pzx.mrom",
            pzx_memmap[ID_MROM].size, &error_fatal);
    memory_region_add_subregion(sysmem, pzx_memmap[ID_MROM].base, &state->mrom);

    memory_region_init_ram(&state->sram, NULL, "pzx.sram",
            pzx_memmap[ID_SRAM].size, &error_fatal);
    memory_region_add_subregion(sysmem, pzx_memmap[ID_SRAM].base, &state->sram);

    memory_region_init_ram(&state->dram, NULL, "pzx.dram",
            pzx_memmap[ID_DRAM].size, &error_fatal);
    memory_region_add_subregion(sysmem, pzx_memmap[ID_DRAM].base, &state->dram);

    state->gic = qdev_new(TYPE_ARM_GICV3);
    uint32_t redist0_capacity = pzx_memmap[ID_GIC_REDIST].size / GICV3_REDIST_SIZE;
    uint32_t redist0_count = MIN(machine->smp.cpus, redist0_capacity);
    QList *redist_list = qlist_new();
    qlist_append_int(redist_list, redist0_count);
    qdev_prop_set_uint32(state->gic, "revision", 3);
    qdev_prop_set_uint32(state->gic, "num-cpu", machine->smp.cpus);
    qdev_prop_set_uint32(state->gic, "num-irq", 32 + 64);
    qdev_prop_set_array(state->gic, "redist-region-count", redist_list);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(state->gic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(state->gic), 0, pzx_memmap[ID_GIC_DIST].base);
    sysbus_mmio_map(SYS_BUS_DEVICE(state->gic), 1, pzx_memmap[ID_GIC_REDIST].base);

    state->refclk24m = clock_new(OBJECT(machine), "refclk24m");
    clock_set_hz(state->refclk24m, 24000000);

    // connect cpu to gic
    const int timer_irq[] = {
        [GTIMER_PHYS] = ARCH_TIMER_NS_EL1_IRQ,
        [GTIMER_VIRT] = ARCH_TIMER_VIRT_IRQ,
        [GTIMER_HYP]  = ARCH_TIMER_NS_EL2_IRQ,
        [GTIMER_SEC]  = ARCH_TIMER_S_EL1_IRQ,
        [GTIMER_HYPVIRT] = ARCH_TIMER_NS_EL2_VIRT_IRQ,
        [GTIMER_S_EL2_PHYS] = ARCH_TIMER_S_EL2_IRQ,
        [GTIMER_S_EL2_VIRT] = ARCH_TIMER_S_EL2_VIRT_IRQ,
    };

    for (i = 0; i < machine->smp.cpus; i++)
    {
        DeviceState *cpudev = DEVICE(state->cpu[i]);
        int ppi_base = 64 + i * 32;
        for (unsigned irq = 0; irq < ARRAY_SIZE(timer_irq); irq++)
        {
            qdev_connect_gpio_out(cpudev, irq, qdev_get_gpio_in(state->gic, ppi_base + timer_irq[irq]));
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(state->gic), i + 0 * machine->smp.cpus, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(state->gic), i + 1 * machine->smp.cpus, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(state->gic), i + 2 * machine->smp.cpus, qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(state->gic), i + 3 * machine->smp.cpus, qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }

    DeviceState *pl011_0 = qdev_new(TYPE_PL011);
    qdev_prop_set_chr(pl011_0, "chardev", serial_hd(0));
    qdev_connect_clock_in(pl011_0, "clk", state->refclk24m);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(pl011_0), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(pl011_0), 0, pzx_memmap[ID_UART0].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(pl011_0), 0, qdev_get_gpio_in(state->gic, IRQ_UART0));

    DeviceState *pl011_1 = qdev_new(TYPE_PL011);
    qdev_prop_set_chr(pl011_1, "chardev", serial_hd(1));
    qdev_connect_clock_in(pl011_1, "clk", state->refclk24m);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(pl011_1), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(pl011_1), 0, pzx_memmap[ID_UART1].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(pl011_1), 0, qdev_get_gpio_in(state->gic, IRQ_UART1));

    DeviceState *sdhost = qdev_new("pl181");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sdhost), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sdhost), 0, pzx_memmap[ID_SD].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(sdhost), 0, qdev_get_gpio_in(state->gic, IRQ_SD));
    DriveInfo *drvinfo = drive_get(IF_SD, 0, 0);
    if (drvinfo)
    {
        DeviceState *sdcard = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(sdcard, "drive", blk_by_legacy_dinfo(drvinfo), &error_fatal);
        qdev_realize_and_unref(sdcard, qdev_get_child_bus(sdhost, "sd-bus"), &error_fatal);
    }

    DeviceState *sysctl = qdev_new(TYPE_PZX_SYSCTL);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sysctl), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sysctl), 0, pzx_memmap[ID_SYSCTL].base);

    DeviceState *spi0 = qdev_new(TYPE_PZX_SPI);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(spi0), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(spi0), 0, pzx_memmap[ID_SPI0].base);

    DeviceState *net_dev = qdev_new("virtio-mmio");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(net_dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(net_dev), 0, pzx_memmap[ID_VIRTIO_NET].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(net_dev), 0, qdev_get_gpio_in(state->gic, IRQ_VIRTIO_NET));

    DeviceState *gpio = qdev_new("pl061");
    qdev_prop_set_uint32(gpio, "pullups", 0xff);
    qdev_prop_set_uint32(gpio, "pulldowns", 0x00);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, pzx_memmap[ID_GPIO].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0, qdev_get_gpio_in(state->gic, IRQ_GPIO));

    // set button interactions code
    for (i = 0; i < BTN_MAX; i++)
    {
        btns.gpio[i] = qdev_get_gpio_in(gpio, i);
        qemu_set_irq(btns.gpio[i], 1);
    }
    btns.timer = timer_new_ms(QEMU_CLOCK_REALTIME, pzx_btn_release_cb, state);
    btns.pressed = 0;

    rom_add_blob_fixed("bootcode", bootcode, bootcode_size, pzx_memmap[ID_MROM].base);
}

static void pzx_machine_finalize(Object *obj)
{
    (void)obj;

    if (btns.timer)
    {
        timer_del(btns.timer);
        timer_free(btns.timer);
        btns.timer = NULL;
    }
}

static void pzx_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "pzx.arm64.machine";
    mc->init = pzx_machine_init;
    mc->min_cpus = 1;
    mc->max_cpus = MAX_CPUS;
    mc->default_cpus = 2;

// debug code
    object_class_property_add_str(oc, "btn_press", NULL, pzx_set_btn_press_ms);
}

static const TypeInfo pzx_machine_type_info = {
    .name = TYPE_PZX_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(PzxMachineState),
    .instance_finalize = pzx_machine_finalize,
    .class_init = pzx_machine_class_init,
    .interfaces = arm_aarch64_machine_interfaces,
};

static void pzx_machine_register_type(void)
{
    type_register_static(&pzx_sysctl_type_info);
    type_register_static(&pzx_spi_type_info);
    type_register_static(&pzx_machine_type_info);
}
type_init(pzx_machine_register_type)

const unsigned char bootcode[] = {
  0xdf, 0x4f, 0x03, 0xd5, 0xe0, 0x02, 0x00, 0x58, 0x1f, 0x00, 0x00, 0x91,
  0xe0, 0x02, 0x00, 0x58, 0x01, 0x03, 0x00, 0x58, 0x1f, 0x00, 0x01, 0xeb,
  0x6a, 0x00, 0x00, 0x54, 0x1f, 0x84, 0x00, 0xf8, 0xfd, 0xff, 0xff, 0x17,
  0xa0, 0x02, 0x00, 0x58, 0xc1, 0x02, 0x00, 0x58, 0xe2, 0x02, 0x00, 0x58,
  0x3f, 0x00, 0x02, 0xeb, 0x8a, 0x00, 0x00, 0x54, 0x03, 0x84, 0x40, 0xf8,
  0x23, 0x84, 0x00, 0xf8, 0xfc, 0xff, 0xff, 0x17, 0x13, 0x00, 0x00, 0x94,
  0x1f, 0x75, 0x08, 0xd5, 0x9f, 0x37, 0x03, 0xd5, 0xdf, 0x3f, 0x03, 0xd5,
  0x00, 0x00, 0x1f, 0xd6, 0x5f, 0x20, 0x03, 0xd5, 0xff, 0xff, 0xff, 0x17,
  0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x50, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x90, 0x00, 0xc0, 0x11, 0x91, 0xfd, 0x7b, 0xbf, 0xa9,
  0xfd, 0x03, 0x00, 0x91, 0x14, 0x00, 0x00, 0x94, 0x37, 0x00, 0x00, 0x94,
  0x00, 0x00, 0x00, 0x90, 0x00, 0x00, 0x12, 0x91, 0x10, 0x00, 0x00, 0x94,
  0x00, 0x02, 0xa0, 0x52, 0xfd, 0x7b, 0xc1, 0xa8, 0xc0, 0x03, 0x5f, 0xd6,
  0x02, 0x03, 0x80, 0xd2, 0x02, 0x08, 0xa0, 0xf2, 0x00, 0x1c, 0x00, 0x12,
  0x41, 0x00, 0x40, 0xb9, 0xa1, 0x00, 0x28, 0x36, 0x1f, 0x20, 0x03, 0xd5,
  0x1f, 0x20, 0x03, 0xd5, 0x41, 0x00, 0x40, 0xb9, 0xc1, 0xff, 0x2f, 0x37,
  0x01, 0x08, 0xa0, 0xd2, 0x20, 0x00, 0x00, 0xb9, 0xc0, 0x03, 0x5f, 0xd6,
  0x03, 0x00, 0x40, 0x39, 0xe3, 0x01, 0x00, 0x34, 0x02, 0x03, 0x80, 0xd2,
  0x02, 0x08, 0xa0, 0xf2, 0x04, 0x08, 0xa0, 0xd2, 0x1f, 0x20, 0x03, 0xd5,
  0x41, 0x00, 0x40, 0xb9, 0x00, 0x04, 0x00, 0x91, 0xa1, 0x00, 0x28, 0x36,
  0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5, 0x41, 0x00, 0x40, 0xb9,
  0xc1, 0xff, 0x2f, 0x37, 0x83, 0x00, 0x00, 0xb9, 0x03, 0x00, 0x40, 0x39,
  0xe3, 0xfe, 0xff, 0x35, 0xc0, 0x03, 0x5f, 0xd6, 0x1f, 0x20, 0x03, 0xd5,
  0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5, 0x03, 0x01, 0x80, 0xd2,
  0x03, 0x0a, 0xa0, 0xf2, 0x04, 0x00, 0x16, 0x32, 0x5f, 0x00, 0x00, 0x71,
  0x61, 0x44, 0x00, 0xb8, 0x02, 0x88, 0x80, 0x52, 0x00, 0x00, 0x02, 0x2a,
  0xe1, 0x03, 0x03, 0xaa, 0x00, 0x10, 0x84, 0x1a, 0x20, 0x84, 0x02, 0xb8,
  0x20, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37, 0xc0, 0x03, 0x5f, 0xd6,
  0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5,
  0x02, 0x00, 0x00, 0x90, 0x42, 0x60, 0x10, 0x91, 0x01, 0x03, 0x80, 0xd2,
  0x01, 0x08, 0xa0, 0xf2, 0x23, 0x09, 0x80, 0x52, 0x04, 0x08, 0xa0, 0xd2,
  0x20, 0x00, 0x40, 0xb9, 0x42, 0x04, 0x00, 0x91, 0xa0, 0x00, 0x28, 0x36,
  0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5, 0x20, 0x00, 0x40, 0xb9,
  0xc0, 0xff, 0x2f, 0x37, 0x83, 0x00, 0x00, 0xb9, 0x43, 0x00, 0x40, 0x39,
  0xe3, 0xfe, 0xff, 0x35, 0x00, 0x0a, 0xa0, 0xd2, 0xe2, 0x17, 0x80, 0x52,
  0xe3, 0x3f, 0x80, 0x52, 0x01, 0xd0, 0x00, 0x91, 0x02, 0x00, 0x00, 0xb9,
  0x02, 0x80, 0x80, 0x52, 0x03, 0x04, 0x00, 0xb9, 0x1f, 0x08, 0x00, 0xb9,
  0x02, 0x0c, 0x00, 0xb9, 0x1f, 0x20, 0x03, 0xd5, 0x20, 0x00, 0x40, 0xb9,
  0xe0, 0xff, 0x5f, 0x37, 0x00, 0x01, 0x80, 0xd2, 0x00, 0x0a, 0xa0, 0xf2,
  0x43, 0x35, 0x80, 0x52, 0x02, 0xb0, 0x00, 0x91, 0x23, 0x40, 0x1d, 0xb8,
  0x01, 0x89, 0x80, 0x52, 0x01, 0x04, 0x00, 0xb9, 0x1f, 0x20, 0x03, 0xd5,
  0x40, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37, 0x02, 0x01, 0x80, 0xd2,
  0x02, 0x0a, 0xa0, 0xf2, 0x43, 0x10, 0x00, 0x91, 0x40, 0xb0, 0x00, 0x91,
  0x44, 0x30, 0x00, 0x91, 0x06, 0x00, 0x90, 0x52, 0xe6, 0x3f, 0xaa, 0x72,
  0xe7, 0x8e, 0x80, 0x52, 0x25, 0x8d, 0x80, 0x52, 0x1f, 0x20, 0x03, 0xd5,
  0x5f, 0x00, 0x00, 0xb9, 0x67, 0x00, 0x00, 0xb9, 0x01, 0x00, 0x40, 0xb9,
  0xe1, 0xff, 0x5f, 0x37, 0x46, 0x00, 0x00, 0xb9, 0x65, 0x00, 0x00, 0xb9,
  0x01, 0x00, 0x40, 0xb9, 0xe1, 0xff, 0x5f, 0x37, 0x81, 0x00, 0x40, 0xb9,
  0xe1, 0xfe, 0xff, 0x36, 0x9f, 0x40, 0x1f, 0xb8, 0x40, 0x88, 0x80, 0x52,
  0x82, 0x06, 0x80, 0xd2, 0x02, 0x0a, 0xa0, 0xf2, 0x80, 0x80, 0x1f, 0xb8,
  0x1f, 0x20, 0x03, 0xd5, 0x40, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37,
  0x00, 0x01, 0x80, 0xd2, 0x00, 0x0a, 0xa0, 0xf2, 0x01, 0xb0, 0x00, 0x91,
  0x5f, 0x40, 0x1d, 0xb8, 0x62, 0x88, 0x80, 0x52, 0x02, 0x04, 0x00, 0xb9,
  0x20, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37, 0x22, 0x00, 0x5e, 0xb8,
  0x80, 0x02, 0x80, 0xd2, 0x00, 0x0a, 0xa0, 0xf2, 0x01, 0x80, 0x00, 0x91,
  0x42, 0x3c, 0x10, 0x12, 0xe3, 0x88, 0x80, 0x52, 0x02, 0x40, 0x1f, 0xb8,
  0x03, 0x80, 0x1f, 0xb8, 0x20, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37,
  0x00, 0x01, 0x80, 0xd2, 0x00, 0x0a, 0xa0, 0xf2, 0x03, 0x40, 0x80, 0x52,
  0x02, 0xb0, 0x00, 0x91, 0x23, 0x40, 0x1d, 0xb8, 0x01, 0x8a, 0x80, 0x52,
  0x01, 0x04, 0x00, 0xb9, 0x1f, 0x20, 0x03, 0xd5, 0x40, 0x00, 0x40, 0xb9,
  0xe0, 0xff, 0x5f, 0x37, 0x02, 0x00, 0x00, 0x90, 0x42, 0xa0, 0x10, 0x91,
  0x01, 0x03, 0x80, 0xd2, 0x01, 0x08, 0xa0, 0xf2, 0x83, 0x09, 0x80, 0x52,
  0x04, 0x08, 0xa0, 0xd2, 0x20, 0x00, 0x40, 0xb9, 0x42, 0x04, 0x00, 0x91,
  0xa0, 0x00, 0x28, 0x36, 0x1f, 0x20, 0x03, 0xd5, 0x1f, 0x20, 0x03, 0xd5,
  0x20, 0x00, 0x40, 0xb9, 0xc0, 0xff, 0x2f, 0x37, 0x83, 0x00, 0x00, 0xb9,
  0x43, 0x00, 0x40, 0x39, 0xe3, 0xfe, 0xff, 0x35, 0x80, 0x04, 0x80, 0xd2,
  0x00, 0x0a, 0xa0, 0xf2, 0x01, 0x00, 0x80, 0x12, 0x02, 0x00, 0x82, 0x52,
  0x01, 0x00, 0x00, 0xb9, 0x63, 0x12, 0x80, 0x52, 0x02, 0x04, 0x00, 0xb9,
  0x01, 0x40, 0x00, 0x91, 0x03, 0x08, 0x00, 0xb9, 0x42, 0x8a, 0x80, 0x52,
  0x1f, 0x40, 0x1e, 0xb8, 0x02, 0x80, 0x1e, 0xb8, 0x20, 0x00, 0x40, 0xb9,
  0xe0, 0xff, 0x5f, 0x37, 0x83, 0x06, 0x80, 0xd2, 0x03, 0x0a, 0xa0, 0xf2,
  0x64, 0x30, 0x01, 0x91, 0x02, 0x02, 0xa0, 0xd2, 0x60, 0x00, 0x40, 0xb9,
  0xa0, 0x00, 0x98, 0x36, 0x81, 0x06, 0x80, 0xd2, 0x01, 0x0a, 0xa0, 0xf2,
  0x20, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x9f, 0x37, 0xe0, 0x03, 0x02, 0xaa,
  0x81, 0x00, 0x40, 0xb9, 0x01, 0x44, 0x00, 0xb8, 0x1f, 0x04, 0x44, 0xf1,
  0x21, 0x03, 0x00, 0x54, 0x01, 0x01, 0x80, 0xd2, 0x01, 0x0a, 0xa0, 0xf2,
  0x80, 0x89, 0x80, 0x52, 0x3f, 0x44, 0x00, 0xb8, 0x20, 0x84, 0x02, 0xb8,
  0x20, 0x00, 0x40, 0xb9, 0xe0, 0xff, 0x5f, 0x37, 0x02, 0x00, 0x00, 0x90,
  0x42, 0x40, 0x11, 0x91, 0x01, 0x03, 0x80, 0xd2, 0x01, 0x08, 0xa0, 0xf2,
  0x63, 0x08, 0x80, 0x52, 0x04, 0x08, 0xa0, 0xd2, 0x20, 0x00, 0x40, 0xb9,
  0x42, 0x04, 0x00, 0x91, 0xa0, 0x00, 0x28, 0x36, 0x1f, 0x20, 0x03, 0xd5,
  0x1f, 0x20, 0x03, 0xd5, 0x20, 0x00, 0x40, 0xb9, 0xc0, 0xff, 0x2f, 0x37,
  0x83, 0x00, 0x00, 0xb9, 0x43, 0x00, 0x40, 0x39, 0xe3, 0xfe, 0xff, 0x35,
  0xc0, 0x03, 0x5f, 0xd6, 0xe2, 0x03, 0x00, 0xaa, 0xdc, 0xff, 0xff, 0x17,
  0x00, 0x00, 0x00, 0x00, 0x49, 0x6e, 0x69, 0x74, 0x20, 0x53, 0x44, 0x2e,
  0x2e, 0x2e, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4c, 0x6f, 0x61, 0x64,
  0x69, 0x6e, 0x67, 0x20, 0x63, 0x6f, 0x64, 0x65, 0x20, 0x66, 0x72, 0x6f,
  0x6d, 0x20, 0x73, 0x64, 0x20, 0x74, 0x6f, 0x20, 0x73, 0x72, 0x61, 0x6d,
  0x2e, 0x2e, 0x2e, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x43, 0x6f, 0x64, 0x65, 0x20, 0x6c, 0x6f, 0x61, 0x64, 0x65, 0x64, 0x20,
  0x74, 0x6f, 0x20, 0x73, 0x72, 0x61, 0x6d, 0x20, 0x73, 0x75, 0x63, 0x63,
  0x65, 0x73, 0x73, 0x2e, 0x0a, 0x00, 0x00, 0x00, 0x42, 0x6f, 0x6f, 0x74,
  0x20, 0x4d, 0x52, 0x4f, 0x4d, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x53, 0x74, 0x61, 0x72, 0x74, 0x20, 0x52, 0x75, 0x6e, 0x20, 0x4c, 0x6f,
  0x61, 0x64, 0x65, 0x72, 0x2e, 0x2e, 0x2e, 0x0a, 0x00, 0x00, 0x00, 0x00,
  0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x7a, 0x52, 0x00,
  0x04, 0x78, 0x1e, 0x01, 0x1b, 0x0c, 0x1f, 0x00, 0x10, 0x00, 0x00, 0x00,
  0x18, 0x00, 0x00, 0x00, 0x0c, 0xfc, 0xff, 0xff, 0x30, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00,
  0x28, 0xfc, 0xff, 0xff, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x10, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x64, 0xfc, 0xff, 0xff,
  0x34, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00,
  0x54, 0x00, 0x00, 0x00, 0x90, 0xfc, 0xff, 0xff, 0x94, 0x02, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00, 0x00,
  0x8c, 0xfb, 0xff, 0xff, 0x30, 0x00, 0x00, 0x00, 0x00, 0x43, 0x0e, 0x10,
  0x9d, 0x02, 0x9e, 0x01, 0x48, 0xde, 0xdd, 0x0e, 0x00, 0x00, 0x00, 0x00,
  0x01, 0x1b, 0x03, 0x3b, 0x78, 0xff, 0xff, 0xff, 0x05, 0x00, 0x00, 0x00,
  0x74, 0xfb, 0xff, 0xff, 0xe0, 0xff, 0xff, 0xff, 0xa4, 0xfb, 0xff, 0xff,
  0x90, 0xff, 0xff, 0xff, 0xd4, 0xfb, 0xff, 0xff, 0xa4, 0xff, 0xff, 0xff,
  0x24, 0xfc, 0xff, 0xff, 0xb8, 0xff, 0xff, 0xff, 0x64, 0xfc, 0xff, 0xff,
  0xcc, 0xff, 0xff, 0xff
};
const int bootcode_size = sizeof(bootcode);
