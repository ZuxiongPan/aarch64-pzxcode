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
#include "hw/virtio/virtio-mmio.h"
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
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>

/************************************************************
--------------------- Sysctl Device -------------------------
************************************************************/
#define TYPE_PZX_SYSCTL "pzx-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(PzxSysctlState, PZX_SYSCTL)

#define SYSCTL_REG_REBOOT 0x000

struct PzxSysctlState {
    SysBusDevice parent;
    MemoryRegion iomem;
};

static uint64_t pzx_sysctl_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t ret = 0xffffffff;

    switch (addr)
    {
        case SYSCTL_REG_REBOOT:
        default:
            break;
    }

    return ret;
}

static void pzx_sysctl_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    switch (addr)
    {
        case SYSCTL_REG_REBOOT:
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
#define PZX_SPI_FIFO_SIZE       16
#define PZX_SPI_DATA_MAX_BYTES  4
#define PZX_SPI_XFER_LEN_MASK   0xffffu
#define PZX_SPI_NUM_CS          4
#define PZX_SPI_PERIPH_ID_VAL   0x7a783031u // 'zx01'

/* Register offsets */
#define PZX_SPI_REG_CTRL          0x000
#define PZX_SPI_REG_STATUS        0x004
#define PZX_SPI_REG_CLKDIV        0x008
#define PZX_SPI_REG_CS_CTRL       0x00c
#define PZX_SPI_REG_MOSIDATA      0x010
#define PZX_SPI_REG_MISODATA      0x014
#define PZX_SPI_REG_TRANSFER_LEN  0x020
#define PZX_SPI_REG_PERIPH_ID     0x040

#define PZX_SPI_CTRL_ENABLE        (1u << 0)
#define PZX_SPI_CTRL_ENFIFO        (1u << 1)
// Clock Polarity: 0-SCLK idle in low level, 1-SCLK idle in high level
#define PZX_SPI_CTRL_CPOL          (1u << 8)
// Clock Phase: 0-collect data at first edge, change data at second edge
//              1-change data at first edge, collect data at second edge
#define PZX_SPI_CTRL_CPHA          (1u << 9)
#define PZX_SPI_CTRL_MOSIFIFO_CLR  (1u << 10)
#define PZX_SPI_CTRL_MISOFIFO_CLR  (1u << 11)
#define PZX_SPI_CTRL_CFG_MASK      (PZX_SPI_CTRL_ENABLE | PZX_SPI_CTRL_ENFIFO | \
                                    PZX_SPI_CTRL_CPOL | PZX_SPI_CTRL_CPHA)
#define PZX_SPI_CTRL_INITIAL       (PZX_SPI_CTRL_ENABLE | PZX_SPI_CTRL_ENFIFO | \
                                    PZX_SPI_CTRL_CPOL | PZX_SPI_CTRL_CPHA)

#define PZX_SPI_STAT_MOSI_BUSY     (1u << 0)
#define PZX_SPI_STAT_MOSI_READY    (1u << 1)
#define PZX_SPI_STAT_MOSI_FULL     (1u << 2)
#define PZX_SPI_STAT_MISO_BUSY     (1u << 4)
#define PZX_SPI_STAT_MISO_READY    (1u << 5)
#define PZX_SPI_STAT_MISO_FULL     (1u << 6)
#define PZX_SPI_STAT_INITIAL       (PZX_SPI_STAT_MOSI_READY | PZX_SPI_STAT_MISO_READY)

// Chip Select: if ENABLE is set and the real CS-level is same as the CS_POLARITY,
// then the spi slave is selected. Asserted level = POLARITY, idle level = !POLARITY.
#define PZX_SPI_CS_ADDR_MASK       (0xfu)
#define PZX_SPI_CS_ENABLE          (1u << 4)
#define PZX_SPI_CS_POLARITY        (1u << 5)
#define PZX_SPI_CS_CTRL_MASK       (PZX_SPI_CS_ADDR_MASK | PZX_SPI_CS_ENABLE | \
                                    PZX_SPI_CS_POLARITY)

typedef struct PzxSpiState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    SSIBus *ssi;

    uint32_t ctrl;
    uint32_t clkdiv;
    uint32_t cs_ctrl;
    uint32_t transfer_len;  /* 0: legacy 1-byte-per-write mode; else bytes per transfer */
    uint32_t tx_loaded;     /* MOSI bytes accepted through MOSIDATA */
    uint32_t bytes_done;    /* bytes clocked out by the SPI engine */
    uint32_t rx_taken;      /* MISO bytes returned through MISODATA */
    uint8_t mosi_fifo[PZX_SPI_FIFO_SIZE];
    uint8_t miso_fifo[PZX_SPI_FIFO_SIZE];
    uint32_t mosi_head;
    uint32_t mosi_len;
    uint32_t miso_head;
    uint32_t miso_len;
} PzxSpiState;

#define TYPE_PZX_SPI "pzx-spi"
OBJECT_DECLARE_SIMPLE_TYPE(PzxSpiState, PZX_SPI)

/* ENFIFO=1: 16-byte FIFO; ENFIFO=0: falls back to a single-byte holding register */
static inline uint32_t pzx_spi_fifo_depth(PzxSpiState *s)
{
    return (s->ctrl & PZX_SPI_CTRL_ENFIFO) ? PZX_SPI_FIFO_SIZE : 1;
}

/* Bytes moved by one MOSIDATA write or MISODATA read: up to 4 bytes when
 * the FIFO is enabled, otherwise the single-byte holding register. */
static inline uint32_t pzx_spi_data_bytes(PzxSpiState *s)
{
    return (s->ctrl & PZX_SPI_CTRL_ENFIFO) ? PZX_SPI_DATA_MAX_BYTES : 1;
}

/* Current accepted values: powers of two up to the FIFO size (1/2/4/8/16).
 * The transfer counters themselves are length-agnostic, so expanding the
 * supported range later only requires relaxing this validation. */
static bool pzx_spi_transfer_len_valid(uint32_t len)
{
    return len > 0 && len <= PZX_SPI_FIFO_SIZE && (len & (len - 1)) == 0;
}

static void pzx_spi_xfer_reset(PzxSpiState *s)
{
    s->transfer_len = 0;
    s->tx_loaded = 0;
    s->bytes_done = 0;
    s->rx_taken = 0;
}

static bool pzx_spi_xfer_idle(PzxSpiState *s)
{
    bool untouched;
    bool drained;

    if (s->mosi_len || s->miso_len)
    {
        return false;
    }
    if (s->transfer_len == 0)
    {
        return true;
    }

    untouched = s->tx_loaded == 0 && s->bytes_done == 0 && s->rx_taken == 0;
    drained = s->tx_loaded == s->transfer_len &&
              s->bytes_done == s->transfer_len &&
              s->rx_taken == s->transfer_len;
    return untouched || drained;
}

static bool pzx_spi_mosi_push(PzxSpiState *s, uint8_t val)
{
    if (s->mosi_len >= pzx_spi_fifo_depth(s))
    {
        return false;
    }
    s->mosi_fifo[(s->mosi_head + s->mosi_len) % PZX_SPI_FIFO_SIZE] = val;
    s->mosi_len++;
    return true;
}

static bool pzx_spi_mosi_pop(PzxSpiState *s, uint8_t *val)
{
    if (s->mosi_len == 0)
    {
        return false;
    }
    *val = s->mosi_fifo[s->mosi_head];
    s->mosi_head = (s->mosi_head + 1) % PZX_SPI_FIFO_SIZE;
    s->mosi_len--;
    return true;
}

static bool pzx_spi_miso_push(PzxSpiState *s, uint8_t val)
{
    if (s->miso_len >= pzx_spi_fifo_depth(s))
    {
        return false;
    }
    s->miso_fifo[(s->miso_head + s->miso_len) % PZX_SPI_FIFO_SIZE] = val;
    s->miso_len++;
    return true;
}

static bool pzx_spi_miso_pop(PzxSpiState *s, uint8_t *val)
{
    if (s->miso_len == 0)
    {
        return false;
    }
    *val = s->miso_fifo[s->miso_head];
    s->miso_head = (s->miso_head + 1) % PZX_SPI_FIFO_SIZE;
    s->miso_len--;
    return true;
}

static uint32_t pzx_spi_get_status(PzxSpiState *s)
{
    uint32_t depth = pzx_spi_fifo_depth(s);
    uint32_t stat = 0;

    if (s->mosi_len > 0)
    {
        stat |= PZX_SPI_STAT_MOSI_BUSY;
    }
    if (s->mosi_len < depth)
    {
        stat |= PZX_SPI_STAT_MOSI_READY;
    }
    if (s->mosi_len >= depth)
    {
        stat |= PZX_SPI_STAT_MOSI_FULL;
    }
    if (s->miso_len > 0)
    {
        stat |= PZX_SPI_STAT_MISO_BUSY;
    }
    if (s->miso_len < depth)
    {
        stat |= PZX_SPI_STAT_MISO_READY;
    }
    if (s->miso_len >= depth)
    {
        stat |= PZX_SPI_STAT_MISO_FULL;
    }

    return stat;
}

static inline bool pzx_spi_cs_valid(PzxSpiState *s)
{
    return !!(s->cs_ctrl & PZX_SPI_CS_ENABLE) &&
           ((s->cs_ctrl & PZX_SPI_CS_ADDR_MASK) < PZX_SPI_NUM_CS);
}

static void pzx_spi_drive_cs(PzxSpiState *s)
{
    uint32_t addr = s->cs_ctrl & PZX_SPI_CS_ADDR_MASK;
    bool enable = !!(s->cs_ctrl & PZX_SPI_CS_ENABLE);
    bool active_high = !!(s->cs_ctrl & PZX_SPI_CS_POLARITY);

    if (!s->ssi)
    {
        return;
    }

    for (int i = 0; i < PZX_SPI_NUM_CS; i++)
    {
        DeviceState *slave = ssi_get_cs(s->ssi, i);
        bool asserted = enable && (i == addr);
        int level = asserted ? (active_high ? 1 : 0) : (active_high ? 0 : 1);

        if (!slave)
        {
            continue;
        }
        if (!object_property_find(OBJECT(slave), SSI_GPIO_CS "[0]"))
        {
            continue;
        }
        qemu_set_irq(qdev_get_gpio_in_named(slave, SSI_GPIO_CS, 0), level);
    }
}

static void pzx_spi_engine_run(PzxSpiState *s)
{
    if (!s->ssi || !(s->ctrl & PZX_SPI_CTRL_ENABLE) || !pzx_spi_cs_valid(s))
    {
        return;
    }

    uint32_t depth = pzx_spi_fifo_depth(s);
    while (s->mosi_len > 0 && s->miso_len < depth)
    {
        uint8_t tx = 0;

        if (s->transfer_len && s->bytes_done >= s->transfer_len)
        {
            break;
        }
        pzx_spi_mosi_pop(s, &tx);
        uint8_t rx = (uint8_t)(ssi_transfer(s->ssi, tx) & 0xffu);
        pzx_spi_miso_push(s, rx);
        if (s->transfer_len)
        {
            s->bytes_done++;
        }
    }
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
        case PZX_SPI_REG_MISODATA:
        {
            uint32_t cnt;

            if (s->transfer_len == 0)
            {
                uint8_t byte = 0;

                if (pzx_spi_miso_pop(s, &byte))
                {
                    val = byte;
                    pzx_spi_engine_run(s);  /* a MISO slot was freed: resume stalled transfers */
                }
                else
                {
                    qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: MISODATA read while MISO FIFO empty\n");
                }
                break;
            }

            if (s->rx_taken >= s->transfer_len)
            {
                qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: MISODATA read after all transfer bytes were read\n");
                break;
            }

            cnt = MIN(pzx_spi_data_bytes(s), s->transfer_len - s->rx_taken);
            if (s->miso_len < cnt)
            {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "pzx-spi: MISODATA read needs %u byte(s), only %u in MISO FIFO\n",
                              cnt, s->miso_len);
                break;
            }
            for (uint32_t i = 0; i < cnt; i++)
            {
                uint8_t byte = 0;

                pzx_spi_miso_pop(s, &byte);
                val |= (uint64_t)byte << (8 * i);
            }
            s->rx_taken += cnt;
            pzx_spi_engine_run(s);  /* reading freed MISO slots: resume clocking */
            break;
        }
        case PZX_SPI_REG_TRANSFER_LEN:
            val = s->transfer_len - s->bytes_done;
            break;
        case PZX_SPI_REG_PERIPH_ID:
            val = PZX_SPI_PERIPH_ID_VAL;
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
        {
            bool any_clear = (v & (PZX_SPI_CTRL_MOSIFIFO_CLR | PZX_SPI_CTRL_MISOFIFO_CLR)) != 0;
            bool enfifo_change = ((v ^ s->ctrl) & PZX_SPI_CTRL_ENFIFO) != 0;

            if (enfifo_change)
            {
                uint32_t mosi_after = (v & PZX_SPI_CTRL_MOSIFIFO_CLR) ? 0 : s->mosi_len;
                uint32_t miso_after = (v & PZX_SPI_CTRL_MISOFIFO_CLR) ? 0 : s->miso_len;

                if (mosi_after || miso_after ||
                    (!any_clear && !pzx_spi_xfer_idle(s)))
                {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "pzx-spi: cannot change ENFIFO with queued data or active transfer\n");
                    break;
                }
            }

            s->ctrl = v & PZX_SPI_CTRL_CFG_MASK;
            if (v & PZX_SPI_CTRL_MOSIFIFO_CLR)
            {
                s->mosi_head = 0;
                s->mosi_len = 0;
            }
            if (v & PZX_SPI_CTRL_MISOFIFO_CLR)
            {
                s->miso_head = 0;
                s->miso_len = 0;
            }
            if (any_clear)
            {
                /* Flushing a FIFO aborts any counted transfer using the old contents. */
                pzx_spi_xfer_reset(s);
            }
            pzx_spi_engine_run(s);
            break;
        }

        case PZX_SPI_REG_CLKDIV:
            s->clkdiv = v & 0xffffu;
            break;

        case PZX_SPI_REG_CS_CTRL:
            s->cs_ctrl = v & PZX_SPI_CS_CTRL_MASK;
            pzx_spi_drive_cs(s);
            pzx_spi_engine_run(s);
            break;

        case PZX_SPI_REG_MOSIDATA:
        {
            uint32_t cnt;

            if (s->transfer_len == 0)
            {
                if (!pzx_spi_mosi_push(s, (uint8_t)(v & 0xffu)))
                {
                    qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: MOSIDATA write while MOSI FIFO full (dropped)\n");
                    break;
                }
                pzx_spi_engine_run(s);
                break;
            }

            if (s->tx_loaded >= s->transfer_len)
            {
                qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: MOSIDATA write after all transfer bytes were loaded\n");
                break;
            }

            cnt = MIN(pzx_spi_data_bytes(s), s->transfer_len - s->tx_loaded);
            if (s->mosi_len + cnt > pzx_spi_fifo_depth(s))
            {
                qemu_log_mask(LOG_GUEST_ERROR, "pzx-spi: MOSIDATA write while MOSI FIFO full (dropped)\n");
                break;
            }
            /* Least significant byte is transmitted first. */
            for (uint32_t i = 0; i < cnt; i++)
            {
                pzx_spi_mosi_push(s, (uint8_t)((v >> (8 * i)) & 0xffu));
            }
            s->tx_loaded += cnt;
            pzx_spi_engine_run(s);
            break;
        }

        case PZX_SPI_REG_TRANSFER_LEN:
            v &= PZX_SPI_XFER_LEN_MASK;
            if (!pzx_spi_transfer_len_valid(v))
            {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "pzx-spi: unsupported TRANSFER_LEN %u (expected 1/2/4/8/16)\n", v);
                break;
            }
            if (!pzx_spi_xfer_idle(s))
            {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "pzx-spi: TRANSFER_LEN write while transfer active or FIFO not empty\n");
                break;
            }
            s->transfer_len = v;
            s->tx_loaded = 0;
            s->bytes_done = 0;
            s->rx_taken = 0;
            break;

        case PZX_SPI_REG_STATUS:
        case PZX_SPI_REG_MISODATA:
        case PZX_SPI_REG_PERIPH_ID:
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
    s->clkdiv = 0x4;    // unused data/register
    s->cs_ctrl = 0x0;
    pzx_spi_xfer_reset(s);

    memset(s->mosi_fifo, 0, sizeof(s->mosi_fifo));
    memset(s->miso_fifo, 0, sizeof(s->miso_fifo));
    s->mosi_head = s->mosi_len = 0;
    s->miso_head = s->miso_len = 0;

    pzx_spi_drive_cs(s);
}

static void pzx_spi_init(Object *obj)
{
    PzxSpiState *s = PZX_SPI(obj);
    SysBusDevice *dev = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &pzx_spi_ops,
            s, TYPE_PZX_SPI, 0x1000);
    sysbus_init_mmio(dev, &s->iomem);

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
------------------ Spi-Slave(CS0) Device --------------------
************************************************************/

#define TYPE_PZX_SPI_SLAVE_TEST "pzx-spi-slave-test"
OBJECT_DECLARE_SIMPLE_TYPE(PzxSpiSlaveTestState, PZX_SPI_SLAVE_TEST)

/*
 * Spi-Slave(CS0) test device.
 *
 * Besides speaking SPI on CS0, the device is a Unix stream socket *server*
 * (default /tmp/spi_test.sock, overridable with SPI_TEST_SOCK_PATH) and
 * py-devices/spi_test.py is its *client*.  The data stream carries raw bytes
 * without any header: whenever 4 MOSI bytes have been collected they are
 * sent to the client, and the 4 bytes the client sends back (the bitwise
 * inverse of the request) are returned on MISO.
 *
 * The server socket is created when the device is realized and accept() is
 * only attempted (non-blocking) when a byte is transferred, so QEMU starts
 * without waiting for the client; when no client is connected, MOSI bytes
 * are dropped and MISO returns 0x00.
 */
#define PZX_SPI_TEST_SOCK_ENV        "SPI_TEST_SOCK_PATH"
#define PZX_SPI_TEST_SOCK_DEFAULT    "/tmp/spi_test.sock"
#define PZX_SPI_TEST_BLOCK_SIZE      4
#define PZX_SPI_TEST_IO_TIMEOUT_MS   500

struct PzxSpiSlaveTestState {
    SSIPeripheral parent_obj;

    int listen_fd;      /* listening socket, -1 when not available */
    int client_fd;      /* connected client, -1 when none */
    char sock_path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    uint8_t tx_block[PZX_SPI_TEST_BLOCK_SIZE];  /* MOSI bytes being collected */
    uint32_t tx_cnt;
    uint8_t rx_block[PZX_SPI_TEST_BLOCK_SIZE];  /* MISO bytes waiting to be returned */
    uint32_t rx_pos;
    uint32_t rx_cnt;
};

static void pzx_spi_test_set_nonblock(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);

    if (flags >= 0) {
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

static void pzx_spi_test_reset_link(PzxSpiSlaveTestState *s)
{
    s->tx_cnt = 0;
    s->rx_pos = 0;
    s->rx_cnt = 0;
}

static void pzx_spi_test_close_client(PzxSpiSlaveTestState *s)
{
    if (s->client_fd >= 0) {
        close(s->client_fd);
        s->client_fd = -1;
        info_report("pzx-spi-slave-test: client disconnected");
    }
    pzx_spi_test_reset_link(s);
}

/* Drop a client that has already closed its end, so a new one can connect. */
static void pzx_spi_test_check_client(PzxSpiSlaveTestState *s)
{
    uint8_t unused;
    ssize_t n;

    if (s->client_fd < 0) {
        return;
    }
    n = recv(s->client_fd, &unused, 1, MSG_PEEK | MSG_DONTWAIT);
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                   errno != EINTR)) {
        pzx_spi_test_close_client(s);
    }
}

/* Non-blocking accept: returns immediately when no client is waiting. */
static void pzx_spi_test_try_accept(PzxSpiSlaveTestState *s)
{
    int fd;

    if (s->client_fd >= 0 || s->listen_fd < 0) {
        return;
    }

    fd = accept(s->listen_fd, NULL, NULL);
    if (fd < 0) {
        return;     /* EAGAIN: no client yet, the VM keeps running */
    }

    pzx_spi_test_set_nonblock(fd);
    s->client_fd = fd;
    pzx_spi_test_reset_link(s);
    info_report("pzx-spi-slave-test: client connected on %s", s->sock_path);
}

/* Wait until @fd is ready for @events or the deadline expires. */
static bool pzx_spi_test_wait(int fd, short events, int64_t deadline_ms)
{
    for (;;) {
        struct pollfd pfd = { .fd = fd, .events = events };
        int64_t remain_ms = deadline_ms - qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
        int rc;

        if (remain_ms <= 0) {
            return false;
        }
        rc = poll(&pfd, 1, (int)MIN(remain_ms, INT_MAX));
        if (rc > 0) {
            return true;
        }
        if (rc == 0 || errno != EINTR) {
            return false;
        }
    }
}

static bool pzx_spi_test_send_all(PzxSpiSlaveTestState *s, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    int64_t deadline_ms = qemu_clock_get_ms(QEMU_CLOCK_REALTIME) +
                          PZX_SPI_TEST_IO_TIMEOUT_MS;

    while (sent < len) {
        ssize_t n = send(s->client_fd, buf + sent, len - sent, MSG_NOSIGNAL);

        if (n > 0) {
            sent += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (!pzx_spi_test_wait(s->client_fd, POLLOUT, deadline_ms)) {
                return false;
            }
            continue;
        }
        return false;   /* EPIPE / ECONNRESET / ... */
    }
    return true;
}

static bool pzx_spi_test_recv_all(PzxSpiSlaveTestState *s, uint8_t *buf, size_t len)
{
    size_t got = 0;
    int64_t deadline_ms = qemu_clock_get_ms(QEMU_CLOCK_REALTIME) +
                          PZX_SPI_TEST_IO_TIMEOUT_MS;

    while (got < len) {
        ssize_t n = recv(s->client_fd, buf + got, len - got, 0);

        if (n > 0) {
            got += (size_t)n;
            continue;
        }
        if (n == 0) {
            return false;   /* client closed the connection */
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            if (!pzx_spi_test_wait(s->client_fd, POLLIN, deadline_ms)) {
                return false;
            }
            continue;
        }
        return false;
    }
    return true;
}

/*
 * Send one block of 4 MOSI bytes and wait for the client's 4 reply bytes.
 * On any failure (timeout, broken pipe, ...) the connection is dropped and
 * the link state reset, so the next block starts block-aligned again.
 */
static bool pzx_spi_test_xfer_block(PzxSpiSlaveTestState *s)
{
    uint8_t reply[PZX_SPI_TEST_BLOCK_SIZE];

    if (!pzx_spi_test_send_all(s, s->tx_block, sizeof(s->tx_block)) ||
        !pzx_spi_test_recv_all(s, reply, sizeof(reply))) {
        pzx_spi_test_close_client(s);
        return false;
    }

    memcpy(s->rx_block, reply, sizeof(reply));
    s->rx_pos = 0;
    s->rx_cnt = sizeof(reply);
    return true;
}

/*
 * Full-duplex single byte transfer.
 *
 * The client only answers after it has received a whole block of 4 bytes,
 * so no reply exists before the 4th MOSI byte of a block has been clocked
 * in.  MOSI bytes are therefore collected in tx_block; once it is full the
 * block is sent to the client and its 4 inverted bytes are queued in
 * rx_block.  Every call returns the next queued MISO byte (or 0x00 while
 * nothing is queued yet), so in streaming terms MISO is the inverted MOSI
 * stream delayed by 3 bytes: MISOn = ~MOSI(n-3) for n > 3, and the first 3
 * bytes return 0x00.
 */
static uint32_t pzx_spi_slave_test_transfer(SSIPeripheral *dev, uint32_t val)
{
    PzxSpiSlaveTestState *s = PZX_SPI_SLAVE_TEST(dev);
    uint8_t byte = (uint8_t)(val & 0xffu);

    pzx_spi_test_check_client(s);
    pzx_spi_test_try_accept(s);

    if (s->client_fd < 0) {
        pzx_spi_test_reset_link(s);
        return 0;
    }

    s->tx_block[s->tx_cnt++] = byte;
    if (s->tx_cnt == PZX_SPI_TEST_BLOCK_SIZE) {
        s->tx_cnt = 0;
        pzx_spi_test_xfer_block(s);
    }

    if (s->rx_pos < s->rx_cnt) {
        return s->rx_block[s->rx_pos++];
    }
    return 0;
}

static void pzx_spi_slave_test_realize(SSIPeripheral *dev, Error **errp)
{
    PzxSpiSlaveTestState *s = PZX_SPI_SLAVE_TEST(dev);
    const char *path = getenv(PZX_SPI_TEST_SOCK_ENV);
    struct sockaddr_un addr;
    int fd;

    s->listen_fd = -1;
    s->client_fd = -1;
    s->sock_path[0] = '\0';
    pzx_spi_test_reset_link(s);

    if (!path || !*path) {
        path = PZX_SPI_TEST_SOCK_DEFAULT;
    }
    if (strlen(path) >= sizeof(addr.sun_path)) {
        info_report("pzx-spi-slave-test: socket path too long: %s", path);
        return;
    }

    fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        info_report("pzx-spi-slave-test: socket() failed: %s", strerror(errno));
        return;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);
    unlink(path);   /* drop a stale socket left behind by a previous run */

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        info_report("pzx-spi-slave-test: bind(%s) failed: %s", path, strerror(errno));
        close(fd);
        return;
    }
    if (listen(fd, 1) < 0) {
        info_report("pzx-spi-slave-test: listen(%s) failed: %s", path, strerror(errno));
        close(fd);
        return;
    }

    pzx_spi_test_set_nonblock(fd);
    s->listen_fd = fd;
    snprintf(s->sock_path, sizeof(s->sock_path), "%s", path);
    info_report("pzx-spi-slave-test: listening on %s", path);
}

static void pzx_spi_slave_test_unrealize(DeviceState *dev)
{
    PzxSpiSlaveTestState *s = PZX_SPI_SLAVE_TEST(dev);

    pzx_spi_test_close_client(s);
    if (s->listen_fd >= 0) {
        close(s->listen_fd);
        s->listen_fd = -1;
    }
    if (s->sock_path[0]) {
        unlink(s->sock_path);
    }
}

/*
 * Called by the SSI core whenever the CS pin level changes.  With
 * cs_polarity = SSI_CS_LOW the argument is true when the pin goes high,
 * i.e. when the slave is deselected: drop any partially collected MOSI
 * block and unread MISO bytes so every SPI transaction starts aligned to
 * a fresh 4-byte block (this also keeps re-runs of a test script clean).
 */
static int pzx_spi_slave_test_set_cs(SSIPeripheral *dev, bool select)
{
    PzxSpiSlaveTestState *s = PZX_SPI_SLAVE_TEST(dev);

    if (select) {
        pzx_spi_test_reset_link(s);
    }
    return 0;
}

static void pzx_spi_slave_test_class_init(ObjectClass *oc, const void *data)
{
    SSIPeripheralClass *ssc = SSI_PERIPHERAL_CLASS(oc);
    DeviceClass *dc = DEVICE_CLASS(oc);

    ssc->realize = pzx_spi_slave_test_realize;
    ssc->transfer = pzx_spi_slave_test_transfer;
    ssc->set_cs = pzx_spi_slave_test_set_cs;
    /* CS0 is active low: selected when the controller drives CS to low level. */
    ssc->cs_polarity = SSI_CS_LOW;
    dc->unrealize = pzx_spi_slave_test_unrealize;
}

static const TypeInfo pzx_spi_slave_test_type_info = {
    .name = TYPE_PZX_SPI_SLAVE_TEST,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(PzxSpiSlaveTestState),
    .class_init = pzx_spi_slave_test_class_init,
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

    /* attach the test spi slave on CS0 (the "cs" property defaults to 0) */
    DeviceState *spi_slave = qdev_new(TYPE_PZX_SPI_SLAVE_TEST);
    ssi_realize_and_unref(spi_slave,
                          (SSIBus *)qdev_get_child_bus(spi0, "ssi"),
                          &error_fatal);

    DeviceState *net_dev = qdev_new(TYPE_VIRTIO_MMIO);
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
    type_register_static(&pzx_spi_slave_test_type_info);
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
