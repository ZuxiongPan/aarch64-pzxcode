# PZX SPI Controller 寄存器规范

- 文档版本：V1.0（设计基线）
- 目标平台：PZX ARM64 QEMU Board
- 控制器类型：SPI Master
- 主要用途：SPI NAND，也预留 SPI NOR 等通用 SPI 从设备
- MMIO 基址：`0x900000`（沿用当前 PZX Board 地址规划）
- MMIO 大小：`0x1000`
- IRQ：3（沿用当前 PZX Board 地址规划）
- FIFO：TX 16 × 8 bit，RX 16 × 8 bit
- 首版数据帧宽度：固定 8 bit
- 首版传输方式：PIO 轮询，随后增加 PIO 中断
- DMA：首版不实现，仅预留扩展

> 本文是 PZX 自定义控制器的建议规范，不是 ARM、Linux 或 PL022 的标准寄存器定义。寄存器语义应在 QEMU 模型、Linux 驱动和设备树中保持一致。

---

## 1. 设计目标与原则

1. 支持 SPI Master，支持 SPI Mode 0～3。
2. 支持 8-bit 数据帧、MSB-first/LSB-first。
3. 提供独立 TX FIFO 和 RX FIFO。
4. 支持软件控制片选，并允许同一个 SPI message 内多个 transfer 之间保持 CS。
5. 支持传输长度、传输计数和完成状态。
6. 支持轮询 PIO；后续支持 FIFO 水位中断。
7. 为 DMA 请求和状态预留扩展位置，但不在 V1.0 实现 DMA 引擎。
8. 首版采用功能级仿真：不必逐个模拟 SCLK 周期，但寄存器、FIFO、传输计数和错误状态必须有一致、可预测的行为。

### 1.1 功能框图

```text
Linux SPI Controller Driver
          |
       MMIO
          |
+--------------------------------------+
|          PZX SPI Controller          |
|                                      |
|  CTRL / CLKDIV / CS_CTRL             |
|  TRANS_LEN / TRANS_CTRL / STATUS     |
|                                      |
|  TX FIFO (16 x 8 bit)                |
|  RX FIFO (16 x 8 bit)                |
|                                      |
|  SPI Transfer Engine                 |
|  - TX FIFO -> SSI                    |
|  - SSI return data -> RX FIFO        |
|  - transfer counter                  |
|  - interrupt status / IRQ            |
|                                      |
|  DMA request interface (future)      |
+--------------------------------------+
          |
       SSI Bus
          |
  SPI NAND / SPI NOR / Other Slaves
```

## 2. 地址空间与寄存器总表

控制器占用 `0x1000` 字节 MMIO 空间。

| Offset | Register | Access | Description |
|---:|---|---|---|
| `0x000` | `CTRL` | R/W | 控制器配置 |
| `0x004` | `STATUS` | R | 当前状态 |
| `0x008` | `CLKDIV` | R/W | SPI 时钟分频 |
| `0x00C` | `CS_CTRL` | R/W | 片选控制 |
| `0x010` | `TXDATA` | W | TX FIFO 数据入口 |
| `0x014` | `RXDATA` | R | RX FIFO 数据出口 |
| `0x018` | `FIFO_CTRL` | R/W | FIFO 控制 |
| `0x01C` | `FIFO_LEVEL` | R | FIFO 当前数据量 |
| `0x020` | `INT_STATUS` | R/W | 中断状态，W1C |
| `0x024` | `INT_ENABLE` | R/W | 中断使能 |
| `0x028` | `INT_THRESHOLD` | R/W | FIFO 中断水位 |
| `0x02C` | `TRANS_LEN` | R/W | 本次传输帧数 |
| `0x030` | `TRANS_CTRL` | R/W | 启动/终止传输 |
| `0x034` | `TRANS_COUNT` | R | 已完成帧数 |
| `0x038` | `DMA_CTRL` | R/W | DMA 控制，V1.0 保留 |
| `0x03C` | `DMA_STATUS` | R | DMA 状态，V1.0 保留 |
| `0xFE0` | `PERIPH_ID` | R | 设备标识 |
| `0xFE4` | `VERSION` | R | 版本号 |

寄存器访问建议使用 32-bit 对齐访问。未定义偏移在 QEMU 中应采用固定策略（例如返回 0 并记录 guest error），不要让未定义访问产生不确定行为。

## 3. 寄存器详细定义

### 3.1 CTRL（0x000）

控制器基本配置。

| Bit | Field | Description |
|---:|---|---|
| 0 | `ENABLE` | 控制器使能，1=使能 |
| 1 | `MASTER` | 主从模式，V1.0 固定为 1 |
| 2 | `CPOL` | SPI 时钟极性 |
| 3 | `CPHA` | SPI 时钟相位 |
| 4 | `LSB_FIRST` | 1=低位先传，0=高位先传 |
| 5 | `LOOPBACK` | 内部环回测试，V1.0 可选 |
| 31:6 | Reserved | 保留，写入忽略、读回 0 |

SPI Mode 对应关系：

| SPI Mode | CPOL | CPHA |
|---|---:|---:|
| Mode 0 | 0 | 0 |
| Mode 1 | 0 | 1 |
| Mode 2 | 1 | 0 |
| Mode 3 | 1 | 1 |

建议复位值：`0x00000002`（MASTER=1，ENABLE=0）。

V1.0 仅支持 Master。Linux 驱动不应声明支持 SPI Slave。

### 3.2 STATUS（0x004）

只读，反映当前状态。

| Bit | Field | Description |
|---:|---|---|
| 0 | `BUSY` | 正在执行传输 |
| 1 | `TX_EMPTY` | TX FIFO 为空 |
| 2 | `TX_FULL` | TX FIFO 已满 |
| 3 | `RX_EMPTY` | RX FIFO 为空 |
| 4 | `RX_FULL` | RX FIFO 已满 |
| 5 | `TX_READY` | TX FIFO 至少有一个空位 |
| 6 | `RX_READY` | RX FIFO 至少有一个有效数据 |
| 7 | `TRANS_DONE` | 最近一次传输已完成，锁存状态 |
| 8 | `RX_OVERFLOW` | RX FIFO 溢出错误，锁存状态 |
| 9 | `TX_UNDERFLOW` | 传输尚未完成但 TX FIFO 无数据，锁存状态 |
| 31:10 | Reserved | 保留 |

建议：
- `BUSY` 由传输引擎维护。
- FIFO 空/满/Ready 位由 FIFO 当前计数动态计算。
- `TRANS_DONE` 在启动新传输时清零，完成时置位。
- 错误位在检测到错误时置位，通过约定的清除机制清除。V1.0 可同时在 `INT_STATUS` 中提供对应 W1C 位。

### 3.3 CLKDIV（0x008）

时钟分频配置。

建议公式：

```text
f_spi = f_src / (2 * (CLKDIV + 1))
```

例如输入时钟 `f_src=24 MHz`：

| CLKDIV | SPI SCLK |
|---:|---:|
| 0 | 12 MHz |
| 1 | 6 MHz |
| 2 | 4 MHz |
| 3 | 3 MHz |
| 5 | 2 MHz |
| 11 | 1 MHz |

- `CLKDIV[15:0]`：分频值。
- `CLKDIV[31:16]`：保留。
- V1.0 可定义固定输入时钟为 24 MHz；如果后续接入 QEMU Clock，应保持相同分频公式。
- 首版不模拟每个时钟边沿，但 Linux 驱动设置的频率必须能通过该公式得到一致的实际频率。
- 若请求频率高于控制器可产生的最高频率，应选择不超过请求值的可用频率。

### 3.4 CS_CTRL（0x00C）

软件控制片选。

| Bit | Field | Description |
|---:|---|---|
| 0 | `CS_ENABLE` | 片选输出使能 |
| 1 | `CS_POLARITY` | 片选极性：0=低有效，1=高有效 |
| 3:2 | `CS_SELECT` | 选择 CS0～CS3 |
| 4 | `CS_LEVEL` | 软件控制片选电平；具体有效电平由 POLARITY 决定 |
| 31:5 | Reserved | 保留 |

建议支持 4 路 CS。V1.0 可先实现 CS0。

CS 与传输长度是两个独立概念：
- `CS_CTRL` 决定从设备是否处于选中状态。
- `TRANS_LEN` 决定当前传输阶段需要交换多少个数据帧。

同一个 `spi_message` 中的多个 `spi_transfer` 可能要求 CS 保持有效。Linux 驱动的 `set_cs()` 应负责片选控制，不应在每个 `transfer_one()` 结束时无条件释放 CS。

### 3.5 TXDATA（0x010）

写入 TX FIFO 的数据端口。

- 每次有效写入低 8 bit，向 TX FIFO 压入一个数据帧。
- FIFO 深度为 16 entries。
- FIFO 满时不得覆盖已有数据。驱动应先检查 `STATUS.TX_FULL` 或 `FIFO_LEVEL`。
- V1.0 采用 8-bit frame，因此每次写入代表一个字节。

示例：

```c
writel(0x9F, base + PZX_SPI_TXDATA);
```

### 3.6 RXDATA（0x014）

读取 RX FIFO 的数据端口。

- 每次读取弹出一个 RX FIFO entry，数据位于返回值低 8 bit。
- RX FIFO 为空时的行为应固定。建议返回 0，并在调试模式记录非法空读；正常驱动必须先检查 `RX_EMPTY`。
- 每个 SPI 发送帧同时会接收一个帧。即使发送命令或 dummy byte，也会产生接收数据。
- TX-only 场景也必须及时排空 RX FIFO，否则可能溢出。

### 3.7 FIFO_CTRL（0x018）

| Bit | Field | Description |
|---:|---|---|
| 0 | `TX_FIFO_CLEAR` | 写 1 清空 TX FIFO，自清零 |
| 1 | `RX_FIFO_CLEAR` | 写 1 清空 RX FIFO，自清零 |
| 2 | `FIFO_ENABLE` | FIFO 使能 |
| 31:3 | Reserved | 保留 |

建议复位后 FIFO 处于使能状态，或由驱动显式使能。无论选择哪种方式，QEMU 和 Linux 驱动必须一致。

### 3.8 FIFO_LEVEL（0x01C）

只读。

| Bit | Field | Description |
|---:|---|---|
| 4:0 | `TX_LEVEL` | TX FIFO 当前 entry 数，0～16 |
| 12:8 | `RX_LEVEL` | RX FIFO 当前 entry 数，0～16 |
| 31:13 | Reserved | 保留 |

5 bit 可表示 0～16。

### 3.9 INT_STATUS（0x020）

中断状态寄存器，采用 W1C（Write One to Clear）。

| Bit | Field | Description |
|---:|---|---|
| 0 | `TX_THRESHOLD` | TX FIFO 达到低水位条件 |
| 1 | `RX_THRESHOLD` | RX FIFO 达到高水位条件 |
| 2 | `TRANS_COMPLETE` | 本次传输完成 |
| 3 | `RX_OVERFLOW` | RX FIFO 溢出 |
| 4 | `TX_UNDERFLOW` | TX FIFO 数据不足 |
| 5 | `DMA_COMPLETE` | DMA 完成，预留 |
| 6 | `DMA_ERROR` | DMA 错误，预留 |
| 31:7 | Reserved | 保留 |

写 1 清除对应状态位，写 0 不影响对应状态位。

需要区分：
- `STATUS` 描述当前状态。
- `INT_STATUS` 描述已经锁存的中断事件。

FIFO 水位是持续条件，而中断状态是事件锁存。实现时必须明确事件产生、W1C 清除和 IRQ 重算规则，避免条件一直成立导致中断无法正确再次触发。

### 3.10 INT_ENABLE（0x024）

中断使能寄存器，位定义与 `INT_STATUS` 对应。

```text
IRQ = ((INT_STATUS & INT_ENABLE) != 0)
```

QEMU 中应在状态或使能寄存器变化后重新计算 IRQ 电平，并通过设备 IRQ 输出连接到 PZX GIC。

### 3.11 INT_THRESHOLD（0x028）

| Bit | Field | Description |
|---:|---|---|
| 4:0 | `TX_THRESHOLD` | TX FIFO 低水位阈值 |
| 12:8 | `RX_THRESHOLD` | RX FIFO 高水位阈值 |
| 31:13 | Reserved | 保留 |

建议默认值：
- TX threshold = 4
- RX threshold = 8

条件定义：
- TX FIFO 当前 entry 数小于等于 TX threshold 时，满足 TX 低水位条件。
- RX FIFO 当前 entry 数大于等于 RX threshold 时，满足 RX 高水位条件。

阈值范围应限制在 0～16。应明确阈值事件是边沿触发锁存，还是条件持续期间保持；建议在 FIFO 水位跨越阈值时产生事件，并在条件解除后允许下一次跨越重新产生事件。

### 3.12 TRANS_LEN（0x02C）

本次传输需要交换的数据帧数量。

- V1.0 每帧 8 bit，因此长度单位为 byte。
- 建议有效范围 1～65535。
- 0 表示无有效传输，写入 0 后 START 应被拒绝或立即报告配置错误。

例如：

```c
writel(2048, base + PZX_SPI_TRANS_LEN);
```

表示本次传输 2048 个 8-bit frame。

### 3.13 TRANS_CTRL（0x030）

| Bit | Field | Description |
|---:|---|---|
| 0 | `START` | 写 1 启动传输，自清零 |
| 1 | `ABORT` | 写 1 终止传输，自清零 |
| 2 | `CONTINUE` | V1.0 保留 |
| 31:3 | Reserved | 保留 |

启动条件建议：
- `CTRL.ENABLE=1`
- `CTRL.MASTER=1`
- `TRANS_LEN > 0`
- 当前 `BUSY=0`
- CS 已按驱动要求选中
- FIFO 已准备好，或者控制器支持启动后等待 TX 数据

启动时：
1. 清除上一笔传输的完成状态。
2. `TRANS_COUNT` 清零。
3. `BUSY` 置位。
4. 传输引擎开始从 TX FIFO 取数据并通过 SSI 发送。
5. 每完成一个 frame，`TRANS_COUNT` 加一。
6. 完成指定帧数后，`BUSY` 清零，`TRANS_DONE` 和 `INT_STATUS.TRANS_COMPLETE` 置位。

**重要：** 对长度大于 FIFO 深度的传输，控制器必须支持边传输、边补充 TX FIFO、边排空 RX FIFO。不能要求 CPU 在 START 前把全部数据写进 FIFO。

当 TX FIFO 暂时为空但传输尚未完成时，建议暂停传输并等待后续数据，而不是立即判定 underflow。只有在硬件定义为必须连续供数、或发生明确超时/错误时，才报告 underflow。对于 RX-only 传输，控制器应在 TX FIFO 无数据时发送内部 dummy byte（建议 `0xFF`），以产生 SCLK。

### 3.14 TRANS_COUNT（0x034）

只读，表示本次传输已经完成的 frame 数。

例如：

```text
TRANS_LEN   = 2048
TRANS_COUNT = 1024
```

表示已完成 1024 个 frame。

### 3.15 DMA_CTRL（0x038）与 DMA_STATUS（0x03C）

V1.0 只预留，不实现 DMA 引擎。

建议未来定义：

| DMA_CTRL Bit | Field | Description |
|---:|---|---|
| 0 | `TX_DMA_ENABLE` | 允许 TX DMA request |
| 1 | `RX_DMA_ENABLE` | 允许 RX DMA request |
| 2 | `TX_DMA_BURST` | TX burst request 模式 |
| 3 | `RX_DMA_BURST` | RX burst request 模式 |

DMA 的职责边界：
- SPI Controller 提供 TX/RX DMA request。
- 独立 DMA Controller 负责 DRAM 与 SPI FIFO 之间的数据搬运。
- SPI Slave（例如 NAND）不直接访问 Guest DRAM 地址。
- `DMA_CTRL` 不是 DMA 地址寄存器，也不代表 SPI Controller 内置 DMA 引擎。

### 3.16 PERIPH_ID（0xFE0）与 VERSION（0xFE4）

只读标识寄存器，值由 PZX 自行定义。例如：

```text
PERIPH_ID = 0x505A5801
VERSION   = 0x00010000
```

## 4. 传输行为规范

### 4.1 SPI 全双工

SPI 每发送一个 frame，同时接收一个 frame。因此：
- TX-only：发送有效数据，接收数据仍会产生；驱动必须排空 RX FIFO，或控制器提供明确的 RX discard 配置。
- RX-only：发送 dummy data（建议 `0xFF`）产生时钟，同时接收有效数据。
- TX+RX：发送和接收都由驱动提供的 buffer 承载。

不要在 TX-only 场景中忽略 RX FIFO，否则可能发生 RX overflow。

### 4.2 FIFO 和长传输

FIFO 深度是短期缓冲容量，不是一次传输的最大长度。

例如 16-entry FIFO 可以完成 2048-byte 传输：
1. CPU 向 TX FIFO 填入一批数据。
2. 控制器逐帧发送。
3. FIFO 腾出空间后，CPU 继续填充。
4. RX FIFO 中的数据由 CPU 及时读取。
5. 重复直到 `TRANS_COUNT == TRANS_LEN`。

PIO 轮询和 PIO 中断都采用这种分批方式。DMA 未来只是把 CPU 搬运 FIFO 数据的工作交给 DMA Controller。

### 4.3 CS 管理

CS 生命周期与单次 FIFO 搬运、单个 transfer 长度应分开管理。Linux SPI Framework 中一个 `spi_message` 可以由多个 `spi_transfer` 组成，驱动必须遵守 `cs_change` 等语义，不能简单地每个 transfer 完成后都释放 CS。

### 4.4 QEMU SSI 调用

功能级模型可以在传输引擎取出 TX FIFO 数据时调用 QEMU SSI 接口：

```c
uint32_t rx = ssi_transfer(s->ssi, tx);
```

将返回值低 8 bit 放入 RX FIFO。

注意：
- `ssi_transfer()` 的具体调用约定应以当前 QEMU 版本的 SSI API 为准。
- 如果在一次 MMIO 写操作中同步处理整个长传输，可能阻塞 QEMU 主循环，不建议这样做。
- V1.0 可采用分批处理或 bottom half；后续需要模拟传输耗时，再使用 QEMU Timer 驱动异步状态机。
- 不需要为了功能级仿真而逐个模拟每个 SCLK 边沿。

## 5. Linux SPI Controller Driver 对接

建议 Linux 驱动职责映射：

| Linux SPI Framework operation | PZX hardware |
|---|---|
| `setup()` | 配置 CPOL、CPHA、bit order、CLKDIV |
| `set_cs()` | 操作 CS_CTRL |
| `transfer_one()` | 配置长度、启动传输、搬运 FIFO |
| TX buffer | 写 TXDATA |
| RX buffer | 读 RXDATA |
| 状态检查 | STATUS、FIFO_LEVEL |
| IRQ handler | INT_STATUS、INT_ENABLE |
| 传输完成 | TRANS_COUNT、TRANS_DONE |

`transfer_one()` 必须处理：
- TX FIFO 分批填充。
- RX FIFO 及时排空。
- TX-only、RX-only、TX+RX 三种情况。
- 超时和错误恢复。
- 传输完成后正确返回 SPI Core。
- CS 由 `set_cs()` 和 SPI Core 的 message 语义管理。

首版可以先采用轮询 PIO，跑通 SPI NAND 识别和基本读写后，再实现中断 PIO。

## 6. 设备树建议

示意 DTS（IRQ 号、触发类型和父总线 cell 应按现有 PZX DTS 实际定义核对）：

```dts
spi0: spi@900000 {
    compatible = "pzx,pzx-spi";
    reg = <0x0 0x00900000 0x0 0x1000>;

    interrupts = <GIC_SPI 3 IRQ_TYPE_LEVEL_HIGH>;

    #address-cells = <1>;
    #size-cells = <0>;

    status = "okay";

    nand@0 {
        compatible = "spi-nand";
        reg = <0>;
        spi-max-frequency = <12000000>;
    };
};
```

V1.0 使用固定输入时钟时，可以暂时不声明 `clocks`。以后实现时钟树或 QEMU Clock 连接后，再增加相应时钟描述。DTS 的 `interrupts` 编码必须与你现有 GIC 设备树约定一致。

## 7. QEMU 内部状态结构建议

下面是结构示意，实际字段应与寄存器实现保持一致：

```c
#define PZX_SPI_FIFO_DEPTH 16

typedef struct PZXSPIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    SSIBus *ssi;

    /* Control registers */
    uint32_t ctrl;
    uint32_t clkdiv;
    uint32_t cs_ctrl;

    /* FIFO storage and ring indices */
    uint8_t tx_fifo[PZX_SPI_FIFO_DEPTH];
    uint8_t rx_fifo[PZX_SPI_FIFO_DEPTH];

    uint32_t tx_fifo_head;
    uint32_t tx_fifo_tail;
    uint32_t tx_fifo_len;

    uint32_t rx_fifo_head;
    uint32_t rx_fifo_tail;
    uint32_t rx_fifo_len;

    uint32_t fifo_ctrl;
    uint32_t int_threshold;

    /* Interrupt */
    uint32_t int_status;
    uint32_t int_enable;

    /* Transfer */
    uint32_t trans_len;
    uint32_t trans_count;
    uint32_t trans_ctrl;
    bool busy;

    /* DMA reserved */
    uint32_t dma_ctrl;
    uint32_t dma_status;
} PZXSPIState;
```

建议把实现拆分为几个层次：
1. MMIO register read/write。
2. FIFO push/pop。
3. 状态寄存器更新。
4. IRQ 状态计算与输出。
5. SPI transfer engine。
6. SSI Bus 连接与 CS 管理。

不要把所有逻辑都写进 MMIO read/write 回调中。

## 8. 开发阶段建议

| 阶段 | 内容 | 验收目标 |
|---|---|---|
| 1 | MMIO、寄存器复位值 | Linux 能读写寄存器 |
| 2 | TX/RX FIFO | FIFO 入队、出队和满/空状态正确 |
| 3 | SSI Bus、CS、SPI Mode | 能与 SPI NAND 交换数据 |
| 4 | TRANS_LEN、TRANS_COUNT | 短传输和长传输正确 |
| 5 | 轮询 PIO | 完成 SPI NAND ID、Status、Page Read/Program |
| 6 | FIFO 中断 | 中断 PIO 长传输正确 |
| 7 | DMA request + 独立 DMA Controller | DMAEngine 传输正确 |
| 8 | Timer/Clock 仿真 | 按需增加传输耗时和时钟行为 |

## 9. V1.0 推荐参数汇总

| Parameter | Value |
|---|---|
| MMIO base | `0x900000` |
| MMIO size | `0x1000` |
| IRQ | `3` |
| SPI mode | Mode 0～3 |
| Master/Slave | Master only |
| Frame width | 8 bit |
| Bit order | MSB-first / LSB-first |
| TX FIFO | 16 × 8 bit |
| RX FIFO | 16 × 8 bit |
| CS outputs | 最多 4 路，首版先验证 CS0 |
| Input clock | 暂定固定 24 MHz |
| Clock divider | `f_spi = f_src / (2 * (CLKDIV + 1))` |
| PIO | 轮询优先，随后中断 |
| DMA | V1.0 不实现，仅预留 |
| Timing | 首版功能级仿真，不逐周期模拟 |

## 10. 实现前需要冻结的语义

开始写 QEMU 和 Linux 驱动前，建议先确定以下事项，避免两侧行为不一致：

1. FIFO 满时写 TXDATA 的处理方式。
2. FIFO 空时读 RXDATA 的处理方式。
3. TX 暂时为空但传输未完成时，是暂停等待还是报 underflow。
4. TX-only 时 RX 数据由驱动排空，还是由硬件 discard。
5. RX-only 时 dummy byte 的值和生成规则。
6. FIFO 水位中断的锁存、清除和重新触发规则。
7. CS 在多个 transfer 之间保持的具体规则。
8. START 前是否必须填入至少一个 TX frame。
9. ABORT 后 FIFO、计数器、CS 和中断状态如何处理。
10. V1.0 的 `TRANS_LEN` 是否允许 0，以及最大长度。

**总体建议：** V1.0 先实现寄存器、FIFO、CS、SSI、轮询 PIO 和可靠的长传输；确认 SPI NAND 稳定工作后，再增加 FIFO 中断。DMA 和精细时钟仿真放到后续版本。
