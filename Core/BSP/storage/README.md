# W25Q128 参数存储

本模块通过 OCTOSPI1 保存一份应用配置。建议把需要同时生效的参数（例如各轮的原始 PID 增益）放在同一份记录中。每次保存整个快照，最大 240 字节。版本号用于区分数据布局，把不同版本号当作键会覆盖之前的配置。

## 调用顺序

1. 在 `MX_OCTOSPI1_Init()` 之后调用 `storage_init()`，检查返回值。初始化只读状态寄存器和 JEDEC ID。
2. 启动时调用 `storage_load()`。返回 `ERR_OK` 时应用读出的参数。返回 `STORAGE_NO_RECORD` 表示没有校验通过且版本、长度匹配的当前配置，可以采用应用默认值。负返回值表示调用或通信失败，目标缓冲区保留原值。
3. 上位机发来调参命令时，先更新 RAM 中的参数。收到显式保存命令后，在普通任务里调用 `storage_save()`。返回 `ERR_OK` 后再向上位机确认保存成功。擦写接口同步等待，应放在速度环和中断之外。

```c
#include "storage.h"

typedef struct {
    float kp;
    float ki;
    float kd;
} motor_gains_t;

enum { MOTOR_GAINS_VERSION = 1 };

int motor_gains_load(motor_gains_t *gains)
{
    return storage_load(MOTOR_GAINS_VERSION, gains, sizeof(*gains));
}

int motor_gains_save(const motor_gains_t *gains)
{
    return storage_save(MOTOR_GAINS_VERSION, gains, sizeof(*gains));
}
```

应用应检查读出参数的取值范围。保存传给 `pid_tune()` 的原始增益；`struct pid_controller` 中包含运行期指针和已换算的系数。数据结构的字段含义、排列或表示方式改变时，应更新版本号。

## 板级配置和占用空间

当前工程使用 Port1，CLK 为 PB2，NCS 为 PC11，IO0～IO3 依次为 PC3_C、PC10、PE2、PA6。按工程时钟树，192 MHz 内核时钟经 8 分频得到 24 MHz，使用 24 位地址。接受的 JEDEC ID 为 `EF 40 18` 和 `EF 70 18`。读取时若状态寄存器的 QE 位已置位则使用四线数据，否则使用单线读取。模块不会修改芯片保护位或 QE 位。

| 副本 | 占用范围（Flash 芯片内偏移） |
|---|---|
| A | `0xFFE000–0xFFEFFF` |
| B | `0xFFF000–0xFFFFFF` |

这两个扇区须专供参数使用。首次保存会擦除 A 扇区；以后交替擦除并写入下一份记录。记录包含版本、长度、序号和 CRC32，保存后整页读回比对。新副本写入中断时，下次加载使用校验通过的最新副本。数据和版本均相同时跳过擦写。

未初始化或有另一项存储操作正在执行时返回 `ERR_STATE`，上层可以稍后重试。首次上板可先仅调用 `storage_init()` 和 `storage_load()` 验证通信；确认上述两个扇区可用后，再保存并断电重启验证读回。
