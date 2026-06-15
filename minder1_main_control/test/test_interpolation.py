import numpy as np
import matplotlib.pyplot as plt

import unittest

class MyTestCase(unittest.TestCase):
    def test_low_pass_filter(self):

        def apply_low_pass_filter(actions, window_size=7):
            """Apply a simple moving average filter to smooth the actions of an arm."""
            if len(actions) < window_size:
                return actions

            padded_actions = np.pad(actions, ((window_size // 2, window_size // 2), (0, 0)), mode='edge')
            weights = np.ones(window_size) / window_size
            filtered_actions = np.apply_along_axis(lambda m: np.convolve(m, weights, mode='valid'), axis=0,
                                                   arr=padded_actions)

            return filtered_actions

        # 设置随机种子以便结果可复现
        np.random.seed(42)

        # 定义时间步长和周期性变化参数
        time_steps = 7  # 总的时间步数
        small_range = 0.1  # 小范围振荡的最大幅度
        frequency = 5  # 振荡频率，表示每秒振荡次数（假设采样率为 time_steps 秒）

        # 创建时间轴
        t = np.linspace(0, 2 * np.pi, time_steps, endpoint=False)

        # 生成7个关节的小范围来回变化动作序列
        actions = np.zeros((time_steps, 7))
        for joint in range(7):
            # 使用正弦函数生成周期性变化，添加小范围噪声
            base_angle = joint * 0.5  # 每个关节的基础角度不同
            oscillation = small_range * np.sin(frequency * t)  # 周期性振荡
            noise = np.random.normal(0, 0.02, size=time_steps)  # 添加一些随机噪声

            actions[:, joint] = base_angle + oscillation + noise

        # 打印部分原始数据
        print("Original actions (first 10 time steps):\n", actions[:10])

        # 测试不同的窗口大小
        window_sizes = [3, 5, 7]
        filtered_actions_dict = {ws: apply_low_pass_filter(actions, ws) for ws in window_sizes}

        # 打印部分平滑后的数据
        for ws, filtered_actions in filtered_actions_dict.items():
            print(f"\nFiltered actions with window size {ws} (first 10 time steps):\n", filtered_actions[:10])

        # 绘制原始数据与不同窗口大小下的平滑数据对比
        fig, axes = plt.subplots(nrows=7, ncols=1, figsize=(12, 14), sharex=True)

        for joint in range(7):
            ax = axes[joint]
            ax.plot(t, actions[:, joint], label='Original', alpha=0.5)
            for ws, filtered_actions in filtered_actions_dict.items():
                ax.plot(t, filtered_actions[:, joint], label=f'Filtered (ws={ws})')
            ax.set_title(f'Joint {joint + 1}')
            ax.legend()

        plt.tight_layout()
        plt.show()


if __name__ == '__main__':
    unittest.main()
