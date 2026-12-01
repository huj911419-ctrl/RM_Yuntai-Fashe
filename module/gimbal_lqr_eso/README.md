# LQR 和 ESO 参考实现

`src/`、`include/`、`variants/` 中的文件来自 `LYHrmer/gimbal-lqr-eso` 的提交 `3cf6338714413356f747c0b098112fe04e382b06`，按原字节保存。授权条款见 [MIT 许可证](LICENSE)。此目录仅包含双轴控制数学和两个仿真参数头。电机协议头仍由本仓库的 `module/dm_mit` 提供。

现有云台观察固件的 `lqr` 和 `lqr imu` 查询使用这些源码。两份 `variants/` 参数用于仿真和诊断。Pitch 的仿真参数来自上游 GM6020 用例，不能作为 DM4310 实物标定结果。

`python3 tools/gimbal/run_lqr_eso_simulation.py` 在电脑上编译和运行同一提交的三组测试。测试源文件位于 `tests/gimbal_dual/lqr_eso/`，仅调整了两个仿真参数头的包含路径。该目录的角度计算辅助文件只参与主机测试。[上游版本](https://github.com/LYHrmer/gimbal-lqr-eso/tree/3cf6338714413356f747c0b098112fe04e382b06)
