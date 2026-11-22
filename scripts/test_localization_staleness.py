"""验证定位的"点云停滞"保护逻辑（离线纯逻辑测试，不依赖 ROS）。"""


def simulate(
    *,
    scan_age: float,
    odom_age: float,
    scan_stale_timeout: float = 1.0,
    sensor_timeout: float = 5.0,
):
    """复刻 global_localization 开头的停滞判断。"""
    if scan_age > scan_stale_timeout or odom_age > scan_stale_timeout:
        if scan_age > sensor_timeout or odom_age > sensor_timeout:
            return 'hard_stop', '雷达点云或里程计已中断（保持定位状态，等待恢复）'
        return 'skip_icp', (
            f'点云/里程计停滞 {max(scan_age, odom_age):.1f}s'
            '（跳过本轮 ICP，保持上次位姿）'
        )
    return 'proceed', ''


def test_fresh_data_proceeds():
    state, reason = simulate(scan_age=0.1, odom_age=0.05)
    assert state == 'proceed', (state, reason)
    print(f'✓ 数据新鲜 → 继续 ICP')


def test_stale_scan_skips_icp():
    """关键场景：LIO 跳帧 3 秒，scan 停滞 → 必须跳过 ICP，不能算 0.000。"""
    state, reason = simulate(scan_age=3.0, odom_age=0.05)
    assert state == 'skip_icp', (state, reason)
    assert '跳过本轮 ICP' in reason
    print(f'✓ scan 停滞 3s → 跳过 ICP（旧逻辑会算出 0.000）')


def test_stale_odom_skips_icp():
    state, reason = simulate(scan_age=0.1, odom_age=2.0)
    assert state == 'skip_icp', (state, reason)
    print(f'✓ odom 停滞 2s → 跳过 ICP')


def test_hard_timeout():
    state, reason = simulate(scan_age=10.0, odom_age=0.05)
    assert state == 'hard_stop', (state, reason)
    assert '已中断' in reason
    print(f'✓ scan 中断 10s → 标记已中断')


def test_boundary_just_below():
    state, _ = simulate(scan_age=0.99, odom_age=0.1)
    assert state == 'proceed'
    print('✓ 0.99s（阈值内）→ 继续 ICP')


def test_boundary_just_above():
    state, _ = simulate(scan_age=1.01, odom_age=0.1)
    assert state == 'skip_icp'
    print('✓ 1.01s（超阈值）→ 跳过 ICP')


def test_actual_failure_timeline():
    """复现 1795071065→1075 的 10 秒空档。"""
    print('\n复现实测时间线：')
    cases = [
        (0.5, 'proceed', '正常跟踪中'),
        (2.0, 'skip_icp', 'LIO 开始跳帧'),
        (5.0, 'skip_icp', '持续跳帧'),
        (10.0, 'hard_stop', '超过硬超时'),
    ]
    for age, expect, note in cases:
        state, _ = simulate(scan_age=age, odom_age=0.05)
        mark = '✓' if state == expect else '✗'
        print(f'  {mark} scan 停滞 {age:>4.1f}s → {state:<10} ({note})')
        assert state == expect


if __name__ == '__main__':
    test_fresh_data_proceeds()
    test_stale_scan_skips_icp()
    test_stale_odom_skips_icp()
    test_hard_timeout()
    test_boundary_just_below()
    test_boundary_just_above()
    test_actual_failure_timeline()
    print('\n全部通过')
