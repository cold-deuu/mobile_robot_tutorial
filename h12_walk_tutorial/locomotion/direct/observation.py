import torch

def gait_phase(episode_length_buf : torch.Tensor, step_dt : float, period : float) -> torch.Tensor:
    global_phase = (episode_length_buf * step_dt) % period / period

    phase = torch.zeros(episode_length_buf.shape[0], 2, device=episode_length_buf.device)
    phase[:, 0] = torch.sin(global_phase * torch.pi * 2.0)
    phase[:, 1] = torch.cos(global_phase * torch.pi * 2.0)
    return phase