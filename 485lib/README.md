# 上部机构 RS485 协议

## 帧格式

```text
 0      1      2     3      4 ... 3+LEN    4+LEN   5+LEN   6+LEN
+------+------+-----+-----+--------------+-------+-------+-------+
| 0x5A | ADDR | CMD | LEN |     DATA     | CRC_H | CRC_L | 0xA5  |
+------+------+-----+-----+--------------+-------+-------+-------+
  HEAD   目的   命令  长度     载荷        CRC16-CCITT-FALSE   TAIL
```

- `ADDR` 是**目的地址**，不是源地址
- CRC16-CCITT-FALSE：多项式 `0x1021`，初值 `0xFFFF`，覆盖 `ADDR ~ DATA` 最后一个字节
- 单帧最大载荷 32 字节，帧长 = 7 + LEN

### 地址

| 值 | 含义 |
| --- | --- |
| `0x00` | 主站（从板回帧时填这个） |
| `0x01` | Block_Manipulator |
| `0x02` | GripFirstBlock |
| `0xFF` | 广播，从板只处理不回复 |

---

## 命令与动作

**命令字统一是 `0x01`（UPPER_CMD_ACTION），载荷 1 字节动作字。**

### 0x01 Block_Manipulator

| 值 | 动作 | 效果 |
| --- | --- | --- |
| 0 | IDLE | 归位（`climb_down_67` + `climb_down_45` + `Pull_apart_3`） |
| 1 | UP_67 | `climb_up_67()` |
| 2 | DOWN_67 | `climb_down_67()` |
| 3 | UP_45 | `climb_up_45()` |
| 4 | DOWN_45 | `climb_down_45()` |
| 5 | PULL_APART_3 | `Pull_apart_3()` |
| 6 | RETRACT_3 | `Retract_3()` |
| 7 | TURN_12 | `turn_12()` |
| 8 | TURN_BACK_12 | `turn_back_12()` |

回帧：`[当前状态字]`，1 字节。

### 0x02 GripFirstBlock

| 值 | 动作 | 效果 |
| --- | --- | --- |
| 1 | TURN | `turn_12()`，即 `send_rad[0] = turn_rad[0] + 180.0f` |

回帧：`[0x01]`，1 字节（ack）。

---

## 一次完整往返（实际字节）

**主站 → 0x01，动作 TURN_12（=7）**

```text
5A 01 01 01 07 86 92 A5
```

**0x01 → 主站，状态 7**

```text
5A 00 01 01 07 F0 26 A5
```

**主站 → 0x02，动作 TURN（=1）**

```text
5A 02 01 01 01 7D 88 A5
```

**0x02 → 主站，ack**

```text
5A 00 01 01 01 90 E0 A5
```
