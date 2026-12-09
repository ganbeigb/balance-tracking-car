# 驱动库 · F407 版（移植自江协 F103 例程）

> 来源：江协 10-1「软件 I2C 读写 MPU6050」
> 已改动：`stm32f10x.h → stm32f4xx.h`、`APB2 → AHB1`、`Out_OD → OUT+OType_OD`、`Delay_us → MyDelay`
> 验证：4 个 `.c` 已用 ARMCC V5.06（C90）单独编译通过，0 error 0 warning

---

## 文件清单

| 文件 | 作用 |
|---|---|
| `OLED.c` / `OLED.h` | OLED 显示：初始化、清屏、显示字符/字符串/数字 |
| `OLED_Font.h` | 字库（8×16 点阵，不要改） |
| `MPU6050.c` / `MPU6050.h` | 六轴读取：初始化、读 ID、读数据 |
| `MPU6050_Reg.h` | 寄存器地址表（不要改） |
| `MyI2C.c` / `MyI2C.h` | 软件 I2C 协议层（给 MPU6050 用） |
| `MyDelay.c` / `MyDelay.h` | DWT 微秒延时，**不占用 SysTick** |

---

## 接线（两条独立 I2C 总线）

### OLED → PB8 / PB9

| OLED | 接到 |
|---|---|
| GND | GND |
| VCC | 3.3V |
| SCL | **PB8** |
| SDA | **PB9** |

### MPU6050 → PB10 / PB11

| MPU6050 | 接到 |
|---|---|
| VCC | 3.3V |
| GND | GND |
| SCL | **PB10** |
| SDA | **PB11** |
| AD0 | GND（地址 0x68） |
| INT / XCL / XDA | 空着 |

---

## 怎么加进工程

1. 把整个 `驱动库-F407` 目录拷进工程根目录
2. Keil：新建组 `Hardware` → Add Files → 加入 4 个 `.c`：
   `OLED.c`、`MPU6050.c`、`MyI2C.c`、`MyDelay.c`
3. 魔术棒 → C/C++ → Include Paths 加一条：

```
.\驱动库-F407
```

4. 编译

---

## 调用顺序（很重要）

```c
MyDelay_Init();      /* 先备好微秒延时，I2C 要用 */
OLED_Init();
MPU6050_Init();
```

**`MyDelay_Init()` 必须在 `MPU6050_Init()` 之前**，否则 I2C 时序里 `Delay_us` 不工作。

> 如果你的工程里用了 SysTick 做 1ms 心跳（`g_ms_tick`），**两者不冲突**：
> MyDelay 用 DWT 周期计数器，SysTick 继续管毫秒。

---

## API

```c
/* OLED */
OLED_Init(void);
OLED_Clear(void);
OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);          /* 行1~4，列1~16 */
OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

/* MPU6050 */
void    MPU6050_Init(void);
uint8_t MPU6050_GetID(void);          /* 应返回 0x68 */
void    MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);
```

**坐标系统**：`Line` 1~4（64/16=4 行），`Column` 1~16（128/8=16 列）。

---

## 最小测试程序

```c
#include "stm32f4xx.h"
#include "OLED.h"
#include "MPU6050.h"
#include "MyDelay.h"

int main(void)
{
    int16_t ax, ay, az, gx, gy, gz;
    uint8_t id;

    MyDelay_Init();
    OLED_Init();
    MPU6050_Init();

    id = MPU6050_GetID();               /* 先验 I2C：应为 0x68 */

    OLED_ShowString(1, 1, "MPU6050");
    OLED_ShowString(2, 1, "ID:");
    OLED_ShowHexNum(2, 4, id, 2);

    while (1)
    {
        MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);

        OLED_ShowString(3, 1, "A:");
        OLED_ShowSignedNum(3, 3, az, 5);     /* 静止时应约 +8192 */

        OLED_ShowString(4, 1, "G:");
        OLED_ShowSignedNum(4, 3, gx, 5);

        Delay_ms(100);                       /* 10Hz 刷新 */
    }
}
```

---

## 为什么一个字符占 2 行

`OLED_ShowChar` 用的是 **8×16 点阵**：宽 8 列（1 列 = 1 字节），高 16 行 = **2 页**。

所以：

- 屏幕 64 行 ÷ 16 = **只能显示 4 行字**
- 一列最多 128 ÷ 8 = **16 个字符**

---

## 与江协原版的差异（就 4 处）

| 原版 | 现在 |
|---|---|
| `#include "stm32f10x.h"` | `#include "stm32f4xx.h"` |
| `RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ...)` | `RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ...)` |
| `GPIO_Mode_Out_OD` | `GPIO_Mode_OUT` + `GPIO_OType_OD` + `GPIO_PuPd_UP` |
| `Delay_us`（F103 的 SysTick 版） | `MyDelay` 的 DWT 版 |

另外把 `GPIO_InitTypeDef` 的声明挪到了函数开头，兼容 C90。
