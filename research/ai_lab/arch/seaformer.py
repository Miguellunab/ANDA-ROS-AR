"""Implementación PyTorch independiente de SeaFormer-Tiny (PaddleSeg / fudan-zvg)."""

from __future__ import annotations

import pickle

import torch
import torch.nn as nn
import torch.nn.functional as F


def _make_divisible(v: float, divisor: int, min_value: int | None = None) -> int:
    if min_value is None:
        min_value = divisor
    new_v = max(min_value, int(v + divisor / 2) // divisor * divisor)
    if new_v < 0.9 * v:
        new_v += divisor
    return new_v


class ConvBN(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 1,
        stride: int = 1,
        padding: int = 0,
        dilation: int = 1,
        groups: int = 1,
    ) -> None:
        super().__init__()
        self._conv = nn.Conv2d(
            in_channels, out_channels, kernel_size=kernel_size, stride=stride,
            padding=padding, dilation=dilation, groups=groups, bias=False,
        )
        self._batch_norm = nn.BatchNorm2d(out_channels)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self._batch_norm(self._conv(x))


class ConvBNReLU(nn.Module):
    def __init__(self, in_channels: int, out_channels: int, kernel_size: int = 1, stride: int = 1, groups: int = 1) -> None:
        super().__init__()
        self._conv = nn.Conv2d(
            in_channels, out_channels, kernel_size=kernel_size, stride=stride,
            padding=kernel_size // 2, groups=groups, bias=False,
        )
        self._batch_norm = nn.BatchNorm2d(out_channels)
        self.relu = nn.ReLU()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.relu(self._batch_norm(self._conv(x)))


class SeaMLP(nn.Module):
    def __init__(self, in_features: int, hidden_features: int, act_layer=nn.ReLU6) -> None:
        super().__init__()
        self.fc1 = ConvBN(in_features, hidden_features, 1)
        self.dwconv = nn.Conv2d(hidden_features, hidden_features, 3, 1, 1, bias=True, groups=hidden_features)
        self.act = act_layer()
        self.fc2 = ConvBN(hidden_features, in_features, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.fc2(self.act(self.dwconv(self.fc1(x))))


class InvertedResidual(nn.Module):
    def __init__(self, inp: int, oup: int, ks: int, stride: int, expand_ratio: int) -> None:
        super().__init__()
        self.use_res_connect = stride == 1 and inp == oup
        hidden_dim = int(round(inp * expand_ratio))
        modules: list[nn.Module] = []
        if expand_ratio != 1:
            modules.append(ConvBN(inp, hidden_dim, 1))
            modules.append(nn.ReLU())
        modules.extend(
            [
                ConvBN(hidden_dim, hidden_dim, ks, stride=stride, padding=ks // 2, groups=hidden_dim),
                nn.ReLU(),
                ConvBN(hidden_dim, oup, 1),
            ]
        )
        self.conv = nn.Sequential(*modules)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.use_res_connect:
            return x + self.conv(x)
        return self.conv(x)


class StackedMV2Block(nn.Module):
    def __init__(self, cfgs: list[list[int]], stem: bool, inp_channel: int, in_channels: int = 3) -> None:
        super().__init__()
        self.stem = stem
        if stem:
            self.stem_block = nn.Sequential(ConvBN(in_channels, inp_channel, 3, stride=2, padding=1), nn.ReLU())
        self.layer_names: list[str] = []
        for i, (k, t, c, s) in enumerate(cfgs):
            out_ch = _make_divisible(c, 8)
            name = f"layer{i + 1}"
            setattr(self, name, InvertedResidual(inp_channel, out_ch, ks=k, stride=s, expand_ratio=t))
            inp_channel = out_ch
            self.layer_names.append(name)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.stem:
            x = self.stem_block(x)
        for name in self.layer_names:
            x = getattr(self, name)(x)
        return x


class SqueezeAxialPositionalEmbedding(nn.Module):
    def __init__(self, dim: int, shape: int) -> None:
        super().__init__()
        self.pos_embed = nn.Parameter(torch.zeros(1, dim, shape))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        N = x.shape[-1]
        pe = F.interpolate(self.pos_embed, size=N, mode="linear", align_corners=False)
        return x + pe


class SeaAttention(nn.Module):
    def __init__(self, dim: int, key_dim: int, num_heads: int, attn_ratio: int = 2, act_layer=nn.ReLU6) -> None:
        super().__init__()
        self.num_heads = num_heads
        self.scale = key_dim ** -0.5
        self.nh_kd = key_dim * num_heads
        self.dh = int(attn_ratio * key_dim) * num_heads

        self.to_q = ConvBN(dim, self.nh_kd, 1)
        self.to_k = ConvBN(dim, self.nh_kd, 1)
        self.to_v = ConvBN(dim, self.dh, 1)

        self.proj = nn.Sequential(act_layer(), ConvBN(self.dh, dim, 1))
        self.proj_encode_row = nn.Sequential(act_layer(), ConvBN(self.dh, self.dh, 1))
        self.pos_emb_rowq = SqueezeAxialPositionalEmbedding(self.nh_kd, 16)
        self.pos_emb_rowk = SqueezeAxialPositionalEmbedding(self.nh_kd, 16)
        self.proj_encode_column = nn.Sequential(act_layer(), ConvBN(self.dh, self.dh, 1))
        self.pos_emb_columnq = SqueezeAxialPositionalEmbedding(self.nh_kd, 16)
        self.pos_emb_columnk = SqueezeAxialPositionalEmbedding(self.nh_kd, 16)

        self.dwconv = ConvBN(2 * self.dh, 2 * self.dh, 3, stride=1, padding=1, groups=2 * self.dh)
        self.act = act_layer()
        self.pwconv = ConvBN(2 * self.dh, dim, 1)
        self.sigmoid = nn.Hardsigmoid()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        B, _, H, W = x.shape
        q = self.to_q(x)
        k = self.to_k(x)
        v = self.to_v(x)

        qkv = self.pwconv(self.act(self.dwconv(torch.cat([q, k, v], dim=1))))

        qrow = self.pos_emb_rowq(q.mean(-1)).reshape(B, self.num_heads, -1, H).transpose(2, 3)
        krow = self.pos_emb_rowk(k.mean(-1)).reshape(B, self.num_heads, -1, H)
        vrow = v.mean(-1).reshape(B, self.num_heads, -1, H).transpose(2, 3)
        attn_row = F.softmax(torch.matmul(qrow, krow) * self.scale, dim=-1)
        xx_row = self.proj_encode_row(torch.matmul(attn_row, vrow).transpose(2, 3).reshape(B, self.dh, H, 1))

        qcol = self.pos_emb_columnq(q.mean(-2)).reshape(B, self.num_heads, -1, W).transpose(2, 3)
        kcol = self.pos_emb_columnk(k.mean(-2)).reshape(B, self.num_heads, -1, W)
        vcol = v.mean(-2).reshape(B, self.num_heads, -1, W).transpose(2, 3)
        attn_col = F.softmax(torch.matmul(qcol, kcol) * self.scale, dim=-1)
        xx_col = self.proj_encode_column(torch.matmul(attn_col, vcol).transpose(2, 3).reshape(B, self.dh, 1, W))

        xx = self.proj(v + xx_row + xx_col)
        return self.sigmoid(xx) * qkv


class SeaBlock(nn.Module):
    def __init__(self, dim: int, key_dim: int, num_heads: int, mlp_ratio: float, attn_ratio: int = 2) -> None:
        super().__init__()
        self.attn = SeaAttention(dim, key_dim=key_dim, num_heads=num_heads, attn_ratio=attn_ratio, act_layer=nn.ReLU6)
        self.mlp = SeaMLP(dim, int(dim * mlp_ratio), act_layer=nn.ReLU6)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = x + self.attn(x)
        x = x + self.mlp(x)
        return x


class SeaBasicLayer(nn.Module):
    def __init__(self, block_num: int, embedding_dim: int, key_dim: int, num_heads: int, mlp_ratio: float) -> None:
        super().__init__()
        self.transformer_blocks = nn.ModuleList(
            [SeaBlock(embedding_dim, key_dim, num_heads, mlp_ratio, attn_ratio=2) for _ in range(block_num)]
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        for blk in self.transformer_blocks:
            x = blk(x)
        return x


class SeaFormer(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        cfgs = [
            [[3, 1, 16, 1], [3, 4, 16, 2], [3, 3, 16, 1]],
            [[5, 3, 32, 2], [5, 3, 32, 1]],
            [[3, 3, 64, 2], [3, 3, 64, 1]],
            [[5, 3, 128, 2]],
            [[3, 6, 160, 2]],
        ]
        channels = [16, 16, 32, 64, 128, 160]
        emb_dims = [128, 160]
        key_dims = [16, 24]
        depths = [2, 2]
        mlp_ratios = [2, 4]
        self.num_smb = len(cfgs)
        self.num_trans = len(depths)

        for i in range(self.num_smb):
            setattr(self, f"smb{i + 1}", StackedMV2Block(cfgs[i], stem=(i == 0), inp_channel=channels[i]))
        for i in range(self.num_trans):
            setattr(self, f"trans{i + 1}", SeaBasicLayer(depths[i], emb_dims[i], key_dims[i], num_heads=4, mlp_ratio=mlp_ratios[i]))
        self.feat_channels = [32, 128, 160]

    def forward(self, x: torch.Tensor) -> list[torch.Tensor]:
        outs = []
        for i in range(self.num_smb):
            x = getattr(self, f"smb{i + 1}")(x)
            if i == 1:
                outs.append(x)
            if self.num_trans + i >= self.num_smb:
                x = getattr(self, f"trans{i + self.num_trans - self.num_smb + 1}")(x)
                outs.append(x)
        return outs


class FusionBlock(nn.Module):
    def __init__(self, inp: int, oup: int, embed_dim: int) -> None:
        super().__init__()
        self.local_embedding = ConvBN(inp, embed_dim, kernel_size=1)
        self.global_act = ConvBN(oup, embed_dim, kernel_size=1)
        self.act = nn.Hardsigmoid()

    def forward(self, x_l: torch.Tensor, x_g: torch.Tensor) -> torch.Tensor:
        H, W = x_l.shape[2:]
        local_feat = self.local_embedding(x_l)
        sig_act = F.interpolate(self.act(self.global_act(x_g)), size=(H, W), mode="bilinear", align_corners=False)
        return local_feat * sig_act


class SeaFormerSeg(nn.Module):
    def __init__(self, num_classes: int = 150) -> None:
        super().__init__()
        self.backbone = SeaFormer()
        in_channels = self.backbone.feat_channels
        embed_dims = [64, 96]
        head_channels = 96
        self.linear_fuse = ConvBNReLU(head_channels, head_channels, kernel_size=1, stride=1, groups=head_channels)
        self.cls_seg = nn.Conv2d(head_channels, num_classes, kernel_size=1)
        for i in range(len(embed_dims)):
            fuse = FusionBlock(in_channels[0] if i == 0 else embed_dims[i - 1], in_channels[i + 1], embed_dims[i])
            setattr(self, f"fuse{i + 1}", fuse)
        self.num_fuse = len(embed_dims)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        feats = self.backbone(x)
        x_detail = feats[0]
        for i in range(self.num_fuse):
            x_detail = getattr(self, f"fuse{i + 1}")(x_detail, feats[i + 1])
        feat = self.linear_fuse(x_detail)
        return self.cls_seg(feat)


def build_seaformer_tiny_ade20k(weight_path: str) -> SeaFormerSeg:
    model = SeaFormerSeg(num_classes=150)
    with open(weight_path, "rb") as f:
        raw = pickle.load(f)
    mapped = {}
    for k, v in raw.items():
        if k == "StructuredToParameterName@@":
            continue
        new_k = k.replace("._mean", ".running_mean").replace("._variance", ".running_var")
        mapped[new_k] = torch.from_numpy(v).clone()
    model.load_state_dict(mapped, strict=True)
    model.eval()
    return model
