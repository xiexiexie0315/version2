> 历史文档：本目录已适配为电控5A/02四元数协议。本文0x72命令、符号和旧车参数不适用于当前版本。请阅读[新版文档](../docs/数据与协议说明.md)。

# 0x72 姿态帧

这是新车标定工具接受的候选协议，电控联调前仍需确认业务 ID 和 SHARK 板上 CAN ID。

完整业务帧固定 26 字节，采用 little-endian：

```text
FF 02 72 14 DATA[20] SUM_CHECK ADD_CHECK
```

DATA 字段为 `version:u8`、`flags:u8`、`sequence:u16`、`sample_time_ms:u32`、`yaw:f32`、`pitch:f32`、`roll:f32`。三个角度单位都是弧度。校验覆盖完整帧的 byte[0..23]，算法是逐字节累加得到 `SUM_CHECK`，再对每次累加结果累加得到 `ADD_CHECK`。

`flags` 的 bit0 表示姿态有效，bit1 表示参考姿态重置。保留位必须为 0。固定测试值 `yaw=0.5`、`pitch=0.25`、`roll=-0.125`、`sequence=0x1234`、`sample_time_ms=123456` 的结尾校验应为 `AD FE`。对应的流式解析和单字节分片测试在 `handeye_protocol_self_test` 中。

角度轴向、欧拉旋转顺序、正负号和 body/reference 方向由 `configs/calibration_session.yaml` 的 `attitude` 节控制。未确认前保持 `verified: false`，求解器拒绝生成正式候选结果。
