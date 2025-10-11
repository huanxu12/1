#!/usr/bin/env python3
"""最小化的绑定自检脚本：验证模块可导入并完成 LIO 初始化。"""
import r3live_core


def main() -> None:
    params = r3live_core.LioParams()
    state = r3live_core.State29()
    handle = r3live_core.initialize_lio(params, state)
    assert isinstance(handle, r3live_core.LioHandle)
    _ = handle.dump_current_map()

    imu_proc = r3live_core.ImuProcess()
    imu_state, undistorted = imu_proc.process(state, 0.0, 0.0, [], [])
    assert isinstance(imu_state, r3live_core.State29)

    print("r3live_core bindings OK")


if __name__ == "__main__":
    main()
