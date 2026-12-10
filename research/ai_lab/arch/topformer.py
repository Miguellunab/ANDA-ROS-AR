"""Implementación PyTorch independiente de TopFormer-Small (Apache-2.0, HUSTvl / PaddleSeg)."""

from __future__ import annotations

import pickle

import torch
import torch.nn as nn
import torch.nn.functional as F


def _make_divisible(val: float, divisor: int, min_value: int | None = None) -> int:
    if min_value is None:
        min_value = divisor
    new_v = max(min_value, int(val + divisor / 2) // divisor * divisor)
    if new_v < 0.9 * val:
        new_v += divisor
    return new_v


class HSigmoid(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.relu = nn.ReLU6()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.relu(x + 3.0) / 6.0


class Conv2DBN(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        ks: int = 1,
        stride: int = 1,
        pad: int = 0,
        dilation: int = 1,
        groups: int = 1,
    ) -> None:
        super().__init__()
        self.c = nn.Conv2d(
            in_channels, out_channels, kernel_size=ks, stride=stride, padding=pad,
            dilation=dilation, groups=groups, bias=False,
        )
        self.bn = nn.BatchNorm2d(out_channels)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.bn(self.c(x))


class ConvBNAct(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 1,
        stride: int = 1,
        padding: int = 0,
        groups: int = 1,
        act: type[nn.Module] | None = None,
    ) -> None:
        super().__init__()
        self.conv = nn.Conv2d(
            in_channels, out_channels, kernel_size=kernel_size, stride=stride,
            padding=padding, groups=groups, bias=False,
        )
        self.bn = nn.BatchNorm2d(out_channels)
        self.act = act() if act is not None else nn.Identity()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.act(self.bn(self.conv(x)))


class MLP(nn.Module):
    def __init__(self, in_features: int, hidden_features: int, act_layer=nn.ReLU6) -> None:
        super().__init__()
        self.fc1 = Conv2DBN(in_features, hidden_features)
        self.dwconv = nn.Conv2d(hidden_features, hidden_features, 3, 1, 1, groups=hidden_features, bias=True)
        self.act = act_layer()
        self.fc2 = Conv2DBN(hidden_features, in_features)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.fc1(x)
        x = self.dwconv(x)
        x = self.act(x)
        return self.fc2(x)


class InvertedResidual(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int,
        stride: int,
        expand_ratio: int,
    ) -> None:
        super().__init__()
        hidden_dim = int(round(in_channels * expand_ratio))
        self.use_res_connect = stride == 1 and in_channels == out_channels
        layers: list[nn.Module] = []
        if expand_ratio != 1:
            layers.append(Conv2DBN(in_channels, hidden_dim, ks=1))
            layers.append(nn.ReLU())
        layers.extend(
            [
                Conv2DBN(hidden_dim, hidden_dim, ks=kernel_size, stride=stride, pad=kernel_size // 2, groups=hidden_dim),
                nn.ReLU(),
                Conv2DBN(hidden_dim, out_channels, ks=1),
            ]
        )
        self.conv = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.use_res_connect:
            return x + self.conv(x)
        return self.conv(x)


class TokenPyramidModule(nn.Module):
    def __init__(self, cfgs: list[list[int]], out_indices: list[int], inp_channel: int = 16) -> None:
        super().__init__()
        self.out_indices = out_indices
        self.stem = nn.Sequential(Conv2DBN(3, inp_channel, 3, 2, 1), nn.ReLU())
        self.layer_names: list[str] = []
        for i, (k, t, c, s) in enumerate(cfgs):
            out_ch = _make_divisible(c, 8)
            name = f"layer{i + 1}"
            setattr(self, name, InvertedResidual(inp_channel, out_ch, k, s, t))
            self.layer_names.append(name)
            inp_channel = out_ch

    def forward(self, x: torch.Tensor) -> list[torch.Tensor]:
        outs = []
        x = self.stem(x)
        for i, name in enumerate(self.layer_names):
            x = getattr(self, name)(x)
            if i in self.out_indices:
                outs.append(x)
        return outs


class Attention(nn.Module):
    def __init__(self, dim: int, key_dim: int, num_heads: int, attn_ratio: int = 2, act_layer=nn.ReLU6) -> None:
        super().__init__()
        self.num_heads = num_heads
        self.key_dim = key_dim
        self.nh_kd = key_dim * num_heads
        self.d = int(attn_ratio * key_dim)
        self.dh = self.d * num_heads
        self.to_q = Conv2DBN(dim, self.nh_kd, 1)
        self.to_k = Conv2DBN(dim, self.nh_kd, 1)
        self.to_v = Conv2DBN(dim, self.dh, 1)
        self.proj = nn.Sequential(act_layer(), Conv2DBN(self.dh, dim))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        B, _, H, W = x.shape
        qq = self.to_q(x).reshape(B, self.num_heads, self.key_dim, H * W).transpose(2, 3)
        kk = self.to_k(x).reshape(B, self.num_heads, self.key_dim, H * W)
        vv = self.to_v(x).reshape(B, self.num_heads, self.d, H * W).transpose(2, 3)
        attn = F.softmax(torch.matmul(qq, kk), dim=-1)
        xx = torch.matmul(attn, vv).transpose(2, 3).reshape(B, self.dh, H, W)
        return self.proj(xx)


class Block(nn.Module):
    def __init__(self, dim: int, key_dim: int, num_heads: int, mlp_ratio: float = 2.0, attn_ratio: int = 2) -> None:
        super().__init__()
        self.attn = Attention(dim, key_dim=key_dim, num_heads=num_heads, attn_ratio=attn_ratio, act_layer=nn.ReLU6)
        self.mlp = MLP(dim, int(dim * mlp_ratio), act_layer=nn.ReLU6)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = x + self.attn(x)
        x = x + self.mlp(x)
        return x


class BasicLayer(nn.Module):
    def __init__(self, block_num: int, embedding_dim: int, key_dim: int, num_heads: int, mlp_ratio: float, attn_ratio: int) -> None:
        super().__init__()
        self.transformer_blocks = nn.ModuleList(
            [Block(embedding_dim, key_dim, num_heads, mlp_ratio, attn_ratio) for _ in range(block_num)]
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        for blk in self.transformer_blocks:
            x = blk(x)
        return x


class PyramidPoolAgg(nn.Module):
    def __init__(self, stride: int = 2) -> None:
        super().__init__()
        self.stride = stride

    def forward(self, inputs: list[torch.Tensor]) -> torch.Tensor:
        out = []
        ks = 2 ** len(inputs)
        st = self.stride ** len(inputs)
        for x in inputs:
            out.append(F.avg_pool2d(x, int(ks), int(st)))
            ks //= 2
            st //= 2
        return torch.cat(out, dim=1)


class InjectionMultiSum(nn.Module):
    def __init__(self, in_channels: int, out_channels: int) -> None:
        super().__init__()
        self.local_embedding = ConvBNAct(in_channels, out_channels, kernel_size=1)
        self.global_embedding = ConvBNAct(in_channels, out_channels, kernel_size=1)
        self.global_act = ConvBNAct(in_channels, out_channels, kernel_size=1)
        self.act = HSigmoid()

    def forward(self, x_low: torch.Tensor, x_global: torch.Tensor) -> torch.Tensor:
        xl_hw = x_low.shape[2:]
        local_feat = self.local_embedding(x_low)
        sig_act = F.interpolate(self.act(self.global_act(x_global)), size=xl_hw, mode="bilinear", align_corners=False)
        global_feat = F.interpolate(self.global_embedding(x_global), size=xl_hw, mode="bilinear", align_corners=False)
        return local_feat * sig_act + global_feat


class TopTransformer(nn.Module):
    def __init__(self, cfgs: list[list[int]], injection_out_channels: list[int | None], encoder_out_indices: list[int], num_heads: int = 6) -> None:
        super().__init__()
        self.feat_channels = [c[2] for i, c in enumerate(cfgs) if i in encoder_out_indices]
        self.injection_out_channels = injection_out_channels
        self.trans_out_indices = [1, 2, 3]
        embed_dim = sum(self.feat_channels)
        self.tpm = TokenPyramidModule(cfgs=cfgs, out_indices=encoder_out_indices)
        self.ppa = PyramidPoolAgg(stride=2)
        self.trans = BasicLayer(block_num=4, embedding_dim=embed_dim, key_dim=16, num_heads=num_heads, mlp_ratio=2.0, attn_ratio=2)
        self.SIM = nn.ModuleList(
            [
                InjectionMultiSum(self.feat_channels[i], injection_out_channels[i])
                if i in self.trans_out_indices
                else nn.Identity()
                for i in range(len(self.feat_channels))
            ]
        )

    def forward(self, x: torch.Tensor) -> list[torch.Tensor]:
        outputs = self.tpm(x)
        out = self.trans(self.ppa(outputs))
        xx = torch.split(out, self.feat_channels, dim=1)
        return [self.SIM[i](outputs[i], xx[i]) for i in self.trans_out_indices]


class TopFormerHead(nn.Module):
    def __init__(self, num_classes: int, in_channels: list[int], use_dw: bool = False) -> None:
        super().__init__()
        last_ch = in_channels[0]
        self.linear_fuse = ConvBNAct(
            last_ch, last_ch, kernel_size=1, groups=last_ch if use_dw else 1, act=nn.ReLU,
        )
        self.conv_seg = nn.Conv2d(last_ch, num_classes, kernel_size=1)

    def forward(self, inputs: list[torch.Tensor]) -> torch.Tensor:
        x = inputs[0]
        target_hw = x.shape[2:]
        for feat in inputs[1:]:
            x = x + F.interpolate(feat, size=target_hw, mode="bilinear", align_corners=False)
        x = self.linear_fuse(x)
        return self.conv_seg(x)


class TopFormer(nn.Module):
    def __init__(self, backbone: TopTransformer, num_classes: int = 150, head_use_dw: bool = False) -> None:
        super().__init__()
        self.backbone = backbone
        head_in = [c for c in backbone.injection_out_channels if c is not None]
        self.decode_head = TopFormerHead(num_classes=num_classes, in_channels=head_in, use_dw=head_use_dw)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        feats = self.backbone(x)
        return self.decode_head(feats)


def load_pdparams_into_pytorch(model: nn.Module, pdparams_path: str) -> None:
    with open(pdparams_path, "rb") as f:
        raw = pickle.load(f)
    mapped = {}
    for k, v in raw.items():
        if k == "StructuredToParameterName@@":
            continue
        new_k = k.replace("._mean", ".running_mean").replace("._variance", ".running_var")
        mapped[new_k] = torch.from_numpy(v).clone()
    model.load_state_dict(mapped, strict=True)


def build_topformer_small_ade20k(weight_path: str) -> TopFormer:
    cfgs = [
        [3, 1, 16, 1],
        [3, 4, 24, 2],
        [3, 3, 24, 1],
        [5, 3, 48, 2],
        [5, 3, 48, 1],
        [3, 3, 96, 2],
        [3, 3, 96, 1],
        [5, 6, 128, 2],
        [5, 6, 128, 1],
        [3, 6, 128, 1],
    ]
    backbone = TopTransformer(
        cfgs=cfgs,
        injection_out_channels=[None, 192, 192, 192],
        encoder_out_indices=[2, 4, 6, 9],
        num_heads=6,
    )
    model = TopFormer(backbone=backbone, num_classes=150, head_use_dw=False)
    load_pdparams_into_pytorch(model, weight_path)
    model.eval()
    return model
