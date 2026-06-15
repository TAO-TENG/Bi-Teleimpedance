# utils_stats.py
import torch
from typing import Tuple
import numpy as np
from typing import Union
ArrayLike = Union[np.ndarray, torch.Tensor]

@torch.no_grad()
def ecdf_quantile(values: torch.Tensor, x: torch.Tensor, weights: torch.Tensor = None) -> torch.Tensor:
    """
    经验CDF分位：返回 x 在 values 的经验分布中的分位 p = P(V <= x)。
    values: [K] 近邻能量
    x: [B] 目标能量（可为标量或批量）
    weights: [K] 可选，加权近邻（要求非负，自动归一）。
    返回：p ∈ [0,1], 同维度 [B]
    """
    v = values.detach()
    if weights is None:
        v_sorted, _ = torch.sort(v)
        # 对于每个x，找有多少 <= x
        # 使用广播比较可能会耗内存，改用二分查找
        def searchsorted(sorted_tensor, val):
            # 近似用torch.searchsorted（需要1.6+）
            val = val.to(sorted_tensor.device)
            return torch.searchsorted(sorted_tensor, val, right=True)
        idx = searchsorted(v_sorted, x.unsqueeze(-1)).squeeze(-1).clamp(min=0, max=v_sorted.numel())
        p = idx.float() / float(v_sorted.numel())
        return p
    else:
        # 加权CDF：按values排序同步重排weights，计算累计权重占比
        w = weights.clamp(min=0)
        w = w / (w.sum() + 1e-12)
        v_sorted, idxs = torch.sort(v)
        w_sorted = w[idxs]
        cw = torch.cumsum(w_sorted, dim=0)  # [K]
        # 对每个x，找到最后一个 <= x 的索引
        idx = torch.searchsorted(v_sorted, x.unsqueeze(-1), right=True).squeeze(-1).clamp(min=0, max=v_sorted.numel())
        # 当 idx=0 时累计权重应为0
        cw_pad = torch.cat([torch.zeros(1, device=cw.device), cw], dim=0)  # [K+1]
        p = cw_pad[idx]
        return p

@torch.no_grad()
def robust_location_scale(values: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """
    返回中位数、MAD、IQR（稳健统计）。
    values: [N]
    """
    med = values.median()
    abs_dev = (values - med).abs()
    mad = abs_dev.median() + 1e-12
    q75 = values.quantile(0.75)
    q25 = values.quantile(0.25)
    iqr = (q75 - q25) + 1e-12
    return med, mad, iqr

@torch.no_grad()
def clamp01(x: torch.Tensor) -> torch.Tensor:
    return torch.clamp(x, 0.0, 1.0)

def l2_normalize(obs_cond:ArrayLike,
                 mean: np.ndarray,
                 std: np.ndarray):
    """
    对[n*b, cond_dim]的condition张量先进行均值方差归一化，之后进行l2归一化
    """
    if isinstance(obs_cond, torch.Tensor):
        obs_cond_np = obs_cond.detach().cpu().contiguous().numpy().astype('float32')
    else:
        obs_cond_np = obs_cond
    cond_norm_stack = (obs_cond_np - mean) / (std + 1e-8)  # [1, cond_dim]
    cond_l2 = np.linalg.norm(cond_norm_stack, ord=2, axis=1, keepdims=True)  # [1]
    cond_l2 = np.clip(cond_l2, a_min=1e-12, a_max=None)  # [1]
    cond_norm_stack = cond_norm_stack / cond_l2  # [1, cond_dim]
    return cond_norm_stack.astype("float32")  # [1, cond_dim]
