"""Implementación PyTorch independiente de SegNeXt MSCAN-Tiny + LightHamHead (MMSegmentation)."""

from __future__ import annotations

import torch
import torch.nn as nn
import torch.nn.functional as F


class SegNeXtMLP(nn.Module):
    def __init__(self, in_features: int, hidden_features: int) -> None:
        super().__init__()
        self.fc1 = nn.Conv2d(in_features, hidden_features, 1)
        self.dwconv = nn.Conv2d(hidden_features, hidden_features, 3, 1, 1, bias=True, groups=hidden_features)
        self.act = nn.GELU()
        self.fc2 = nn.Conv2d(hidden_features, in_features, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.fc2(self.act(self.dwconv(self.fc1(x))))


class StemConv(nn.Module):
    def __init__(self, in_channels: int, out_channels: int) -> None:
        super().__init__()
        self.proj = nn.Sequential(
            nn.Conv2d(in_channels, out_channels // 2, kernel_size=3, stride=2, padding=1),
            nn.BatchNorm2d(out_channels // 2),
            nn.GELU(),
            nn.Conv2d(out_channels // 2, out_channels, kernel_size=3, stride=2, padding=1),
            nn.BatchNorm2d(out_channels),
        )

    def forward(self, x: torch.Tensor) -> tuple[torch.Tensor, int, int]:
        x = self.proj(x)
        _, _, H, W = x.shape
        x = x.flatten(2).transpose(1, 2)
        return x, H, W


class MSCAAttention(nn.Module):
    def __init__(self, channels: int) -> None:
        super().__init__()
        self.conv0 = nn.Conv2d(channels, channels, kernel_size=5, padding=2, groups=channels)
        for i, (k, p) in enumerate([(7, 3), (11, 5), (21, 10)]):
            self.add_module(f"conv{i}_1", nn.Conv2d(channels, channels, (1, k), padding=(0, p), groups=channels))
            self.add_module(f"conv{i}_2", nn.Conv2d(channels, channels, (k, 1), padding=(p, 0), groups=channels))
        self.conv3 = nn.Conv2d(channels, channels, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        u = x
        attn = self.conv0(x)
        attn_0 = self.conv0_2(self.conv0_1(attn))
        attn_1 = self.conv1_2(self.conv1_1(attn))
        attn_2 = self.conv2_2(self.conv2_1(attn))
        attn = self.conv3(attn + attn_0 + attn_1 + attn_2)
        return attn * u


class MSCASpatialAttention(nn.Module):
    def __init__(self, in_channels: int) -> None:
        super().__init__()
        self.proj_1 = nn.Conv2d(in_channels, in_channels, 1)
        self.activation = nn.GELU()
        self.spatial_gating_unit = MSCAAttention(in_channels)
        self.proj_2 = nn.Conv2d(in_channels, in_channels, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return x + self.proj_2(self.spatial_gating_unit(self.activation(self.proj_1(x))))


class MSCABlock(nn.Module):
    def __init__(self, channels: int, mlp_ratio: float = 4.0) -> None:
        super().__init__()
        self.norm1 = nn.BatchNorm2d(channels)
        self.attn = MSCASpatialAttention(channels)
        self.norm2 = nn.BatchNorm2d(channels)
        self.mlp = SegNeXtMLP(channels, int(channels * mlp_ratio))
        self.layer_scale_1 = nn.Parameter(1e-2 * torch.ones(channels))
        self.layer_scale_2 = nn.Parameter(1e-2 * torch.ones(channels))

    def forward(self, x: torch.Tensor, H: int, W: int) -> torch.Tensor:
        B, N, C = x.shape
        x = x.permute(0, 2, 1).view(B, C, H, W)
        x = x + self.layer_scale_1.view(1, C, 1, 1) * self.attn(self.norm1(x))
        x = x + self.layer_scale_2.view(1, C, 1, 1) * self.mlp(self.norm2(x))
        return x.view(B, C, N).permute(0, 2, 1)


class OverlapPatchEmbed(nn.Module):
    def __init__(self, patch_size: int = 3, stride: int = 2, in_channels: int = 32, embed_dim: int = 64) -> None:
        super().__init__()
        self.proj = nn.Conv2d(in_channels, embed_dim, kernel_size=patch_size, stride=stride, padding=patch_size // 2)
        self.norm = nn.BatchNorm2d(embed_dim)

    def forward(self, x: torch.Tensor) -> tuple[torch.Tensor, int, int]:
        x = self.norm(self.proj(x))
        _, _, H, W = x.shape
        return x.flatten(2).transpose(1, 2), H, W


class MSCAN(nn.Module):
    def __init__(
        self,
        embed_dims=(32, 64, 160, 256),
        mlp_ratios=(8, 8, 4, 4),
        depths=(3, 3, 5, 2),
    ) -> None:
        super().__init__()
        self.num_stages = len(depths)
        for i in range(self.num_stages):
            if i == 0:
                pe = StemConv(3, embed_dims[0])
            else:
                pe = OverlapPatchEmbed(3, 2, embed_dims[i - 1], embed_dims[i])
            blocks = nn.ModuleList([MSCABlock(embed_dims[i], mlp_ratio=mlp_ratios[i]) for _ in range(depths[i])])
            norm = nn.LayerNorm(embed_dims[i])
            setattr(self, f"patch_embed{i + 1}", pe)
            setattr(self, f"block{i + 1}", blocks)
            setattr(self, f"norm{i + 1}", norm)

    def forward(self, x: torch.Tensor) -> list[torch.Tensor]:
        B = x.shape[0]
        outs = []
        for i in range(self.num_stages):
            pe = getattr(self, f"patch_embed{i + 1}")
            blocks = getattr(self, f"block{i + 1}")
            norm = getattr(self, f"norm{i + 1}")
            x, H, W = pe(x)
            for blk in blocks:
                x = blk(x, H, W)
            x = norm(x).reshape(B, H, W, -1).permute(0, 3, 1, 2).contiguous()
            outs.append(x)
        return outs


class ConvGNAct(nn.Module):
    def __init__(self, in_ch: int, out_ch: int, use_gn: bool = True, use_act: bool = True) -> None:
        super().__init__()
        self.conv = nn.Conv2d(in_ch, out_ch, 1, bias=not use_gn)
        self.gn = nn.GroupNorm(32, out_ch) if use_gn else None
        self.act = nn.ReLU(inplace=True) if use_act else None

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.conv(x)
        if self.gn is not None:
            x = self.gn(x)
        if self.act is not None:
            x = self.act(x)
        return x


class NMF2DDeterministic(nn.Module):
    """NMF2D de LightHamHead con base determinista para exportación ONNX reproducible."""

    def __init__(self, channels: int = 256, md_s: int = 1, md_r: int = 16, eval_steps: int = 7) -> None:
        super().__init__()
        self.S = md_s
        self.R = md_r
        self.eval_steps = eval_steps
        d = channels // md_s
        g = torch.Generator().manual_seed(42)
        bases = torch.rand((md_s, d, md_r), generator=g)
        bases = F.normalize(bases, dim=1)
        self.register_buffer("bases", bases)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        B, C, H, W = x.shape
        D = C // self.S
        N = H * W
        x_mat = x.view(B * self.S, D, N)
        bases = self.bases.repeat(B, 1, 1)
        coef = F.softmax(torch.bmm(x_mat.transpose(1, 2), bases), dim=-1)
        for _ in range(self.eval_steps):
            num_c = torch.bmm(x_mat.transpose(1, 2), bases)
            den_c = coef.bmm(bases.transpose(1, 2).bmm(bases))
            coef = coef * num_c / (den_c + 1e-6)

            num_b = torch.bmm(x_mat, coef)
            den_b = bases.bmm(coef.transpose(1, 2).bmm(coef))
            bases = bases * num_b / (den_b + 1e-6)

        num_c = torch.bmm(x_mat.transpose(1, 2), bases)
        den_c = coef.bmm(bases.transpose(1, 2).bmm(bases))
        coef = coef * num_c / (den_c + 1e-6)
        out = torch.bmm(bases, coef.transpose(1, 2))
        return out.view(B, C, H, W)


class Hamburger(nn.Module):
    def __init__(self, ham_channels: int = 256) -> None:
        super().__init__()
        self.ham_in = ConvGNAct(ham_channels, ham_channels, use_gn=False, use_act=False)
        self.ham = NMF2DDeterministic(channels=ham_channels, md_s=1, md_r=16, eval_steps=7)
        self.ham_out = ConvGNAct(ham_channels, ham_channels, use_gn=True, use_act=False)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        enjoy = F.relu(self.ham_in(x), inplace=True)
        enjoy = self.ham(enjoy)
        enjoy = self.ham_out(enjoy)
        return F.relu(x + enjoy, inplace=True)


class LightHamHead(nn.Module):
    def __init__(self, in_channels=(64, 160, 256), ham_channels: int = 256, num_classes: int = 150) -> None:
        super().__init__()
        self.squeeze = ConvGNAct(sum(in_channels), ham_channels, use_gn=True, use_act=True)
        self.hamburger = Hamburger(ham_channels)
        self.align = ConvGNAct(ham_channels, ham_channels, use_gn=True, use_act=True)
        self.conv_seg = nn.Conv2d(ham_channels, num_classes, 1)

    def forward(self, feats: list[torch.Tensor]) -> torch.Tensor:
        selected = feats[1:4]
        target_hw = selected[0].shape[2:]
        upsampled = [
            selected[0],
            F.interpolate(selected[1], size=target_hw, mode="bilinear", align_corners=False),
            F.interpolate(selected[2], size=target_hw, mode="bilinear", align_corners=False),
        ]
        x = self.squeeze(torch.cat(upsampled, dim=1))
        x = self.hamburger(x)
        x = self.align(x)
        return self.conv_seg(x)


class SegNeXt(nn.Module):
    def __init__(self, num_classes: int = 150) -> None:
        super().__init__()
        self.backbone = MSCAN(embed_dims=(32, 64, 160, 256), mlp_ratios=(8, 8, 4, 4), depths=(3, 3, 5, 2))
        self.decode_head = LightHamHead(in_channels=(64, 160, 256), ham_channels=256, num_classes=num_classes)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.decode_head(self.backbone(x))


def build_segnext_tiny_ade20k(weight_path: str) -> SegNeXt:
    model = SegNeXt(num_classes=150)
    ckpt = torch.load(weight_path, map_location="cpu", weights_only=False)
    sd = ckpt.get("state_dict", ckpt)
    # Filtrar posibles buffers ausentes (bases) sin relajar las capas reales
    model.load_state_dict(sd, strict=False)
    model_keys = set(model.state_dict().keys()) - {"decode_head.hamburger.ham.bases"}
    ckpt_keys = set(sd.keys())
    missing = model_keys - ckpt_keys
    unexpected = ckpt_keys - model_keys
    if missing or unexpected:
        raise RuntimeError(f"SegNeXt mismatch: missing={missing}, unexpected={unexpected}")
    model.eval()
    return model
