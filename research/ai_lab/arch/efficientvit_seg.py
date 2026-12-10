"""Implementación PyTorch independiente de EfficientViT-Seg-B1 (Apache-2.0, MIT Han Lab)."""

from __future__ import annotations

from typing import Optional

import torch
import torch.nn as nn
import torch.nn.functional as F


def _val2tuple(x, n: int = 2) -> tuple:
    if isinstance(x, (list, tuple)):
        return tuple(x)
    return tuple([x] * n)


def _get_same_padding(kernel_size: int) -> int:
    return kernel_size // 2


def _build_act(name: Optional[str]) -> Optional[nn.Module]:
    if name == "relu":
        return nn.ReLU()
    if name == "relu6":
        return nn.ReLU6()
    if name == "hswish":
        return nn.Hardswish()
    if name == "silu":
        return nn.SiLU()
    if name == "gelu":
        return nn.GELU(approximate="tanh")
    return None


def _build_norm(name: Optional[str], num_features: int) -> Optional[nn.Module]:
    if name == "bn2d":
        return nn.BatchNorm2d(num_features, eps=1e-5)
    return None


class ConvLayer(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 3,
        stride: int = 1,
        dilation: int = 1,
        groups: int = 1,
        use_bias: bool = False,
        dropout: float = 0.0,
        norm: Optional[str] = "bn2d",
        act_func: Optional[str] = "relu",
    ) -> None:
        super().__init__()
        padding = _get_same_padding(kernel_size) * dilation
        self.dropout = nn.Dropout2d(dropout, inplace=False) if dropout > 0 else None
        self.conv = nn.Conv2d(
            in_channels,
            out_channels,
            kernel_size=kernel_size,
            stride=stride,
            padding=padding,
            dilation=dilation,
            groups=groups,
            bias=use_bias,
        )
        self.norm = _build_norm(norm, out_channels)
        self.act = _build_act(act_func)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.dropout is not None:
            x = self.dropout(x)
        x = self.conv(x)
        if self.norm is not None:
            x = self.norm(x)
        if self.act is not None:
            x = self.act(x)
        return x


class UpSampleLayer(nn.Module):
    def __init__(self, factor: int = 2, mode: str = "bicubic", align_corners: bool = False) -> None:
        super().__init__()
        self.factor = factor
        self.mode = mode
        self.align_corners = align_corners

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.factor == 1:
            return x
        return F.interpolate(
            x,
            scale_factor=float(self.factor),
            mode=self.mode,
            align_corners=self.align_corners,
        )


class IdentityLayer(nn.Module):
    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return x


class DSConv(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 3,
        stride: int = 1,
        use_bias=False,
        norm=("bn2d", "bn2d"),
        act_func=("relu6", None),
    ) -> None:
        super().__init__()
        use_bias = _val2tuple(use_bias, 2)
        norm = _val2tuple(norm, 2)
        act_func = _val2tuple(act_func, 2)
        self.depth_conv = ConvLayer(
            in_channels, in_channels, kernel_size, stride, groups=in_channels,
            norm=norm[0], act_func=act_func[0], use_bias=use_bias[0],
        )
        self.point_conv = ConvLayer(
            in_channels, out_channels, 1, norm=norm[1], act_func=act_func[1], use_bias=use_bias[1],
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.point_conv(self.depth_conv(x))


class MBConv(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 3,
        stride: int = 1,
        expand_ratio: float = 6.0,
        use_bias=False,
        norm=("bn2d", "bn2d", "bn2d"),
        act_func=("relu6", "relu6", None),
    ) -> None:
        super().__init__()
        use_bias = _val2tuple(use_bias, 3)
        norm = _val2tuple(norm, 3)
        act_func = _val2tuple(act_func, 3)
        mid_channels = round(in_channels * expand_ratio)
        self.inverted_conv = ConvLayer(
            in_channels, mid_channels, 1, stride=1, norm=norm[0], act_func=act_func[0], use_bias=use_bias[0],
        )
        self.depth_conv = ConvLayer(
            mid_channels, mid_channels, kernel_size, stride=stride, groups=mid_channels,
            norm=norm[1], act_func=act_func[1], use_bias=use_bias[1],
        )
        self.point_conv = ConvLayer(
            mid_channels, out_channels, 1, norm=norm[2], act_func=act_func[2], use_bias=use_bias[2],
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.point_conv(self.depth_conv(self.inverted_conv(x)))


class LiteMLA(nn.Module):
    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        heads: Optional[int] = None,
        heads_ratio: float = 1.0,
        dim: int = 8,
        use_bias=False,
        norm=(None, "bn2d"),
        act_func=(None, None),
        kernel_func: str = "relu",
        scales: tuple[int, ...] = (5,),
        eps: float = 1.0e-15,
    ) -> None:
        super().__init__()
        self.eps = eps
        heads = int(in_channels // dim * heads_ratio) if heads is None else heads
        total_dim = heads * dim
        use_bias = _val2tuple(use_bias, 2)
        norm = _val2tuple(norm, 2)
        act_func = _val2tuple(act_func, 2)
        self.dim = dim
        self.qkv = ConvLayer(
            in_channels, 3 * total_dim, 1, use_bias=use_bias[0], norm=norm[0], act_func=act_func[0],
        )
        self.aggreg = nn.ModuleList(
            [
                nn.Sequential(
                    nn.Conv2d(
                        3 * total_dim, 3 * total_dim, scale, padding=_get_same_padding(scale),
                        groups=3 * total_dim, bias=use_bias[0],
                    ),
                    nn.Conv2d(3 * total_dim, 3 * total_dim, 1, groups=3 * heads, bias=use_bias[0]),
                )
                for scale in scales
            ]
        )
        self.kernel_func = _build_act(kernel_func)
        self.proj = ConvLayer(
            total_dim * (1 + len(scales)), out_channels, 1,
            use_bias=use_bias[1], norm=norm[1], act_func=act_func[1],
        )

    def relu_linear_att(self, qkv: torch.Tensor) -> torch.Tensor:
        B, _, H, W = qkv.shape
        qkv = torch.reshape(qkv, (B, -1, 3 * self.dim, H * W))
        q = qkv[:, :, 0 : self.dim]
        k = qkv[:, :, self.dim : 2 * self.dim]
        v = qkv[:, :, 2 * self.dim :]

        q = self.kernel_func(q)
        k = self.kernel_func(k)
        trans_k = k.transpose(-1, -2)
        v = F.pad(v, (0, 0, 0, 1), mode="constant", value=1.0)
        vk = torch.matmul(v, trans_k)
        out = torch.matmul(vk, q)
        out = out[:, :, :-1] / (out[:, :, -1:] + self.eps)
        return torch.reshape(out, (B, -1, H, W))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        qkv = self.qkv(x)
        multi_scale_qkv = [qkv]
        for op in self.aggreg:
            multi_scale_qkv.append(op(qkv))
        qkv = torch.cat(multi_scale_qkv, dim=1)
        out = self.relu_linear_att(qkv)
        return self.proj(out)


class ResidualBlock(nn.Module):
    def __init__(self, main: Optional[nn.Module], shortcut: Optional[nn.Module]) -> None:
        super().__init__()
        self.main = main
        self.shortcut = shortcut

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.main is None:
            return x
        if self.shortcut is None:
            return self.main(x)
        return self.main(x) + self.shortcut(x)


class EfficientViTBlock(nn.Module):
    def __init__(
        self,
        in_channels: int,
        dim: int = 16,
        expand_ratio: float = 4.0,
        norm: str = "bn2d",
        act_func: str = "hswish",
    ) -> None:
        super().__init__()
        self.context_module = ResidualBlock(
            LiteMLA(in_channels=in_channels, out_channels=in_channels, dim=dim, norm=(None, norm)),
            IdentityLayer(),
        )
        self.local_module = ResidualBlock(
            MBConv(
                in_channels=in_channels, out_channels=in_channels, expand_ratio=expand_ratio,
                use_bias=(True, True, False), norm=(None, None, norm), act_func=(act_func, act_func, None),
            ),
            IdentityLayer(),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.local_module(self.context_module(x))


class OpSequential(nn.Module):
    def __init__(self, op_list: list[Optional[nn.Module]]) -> None:
        super().__init__()
        self.op_list = nn.ModuleList([op for op in op_list if op is not None])

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        for op in self.op_list:
            x = op(x)
        return x


class DAGBlock(nn.Module):
    def __init__(
        self,
        inputs: dict[str, nn.Module],
        middle: nn.Module,
        outputs: dict[str, nn.Module],
    ) -> None:
        super().__init__()
        self.input_keys = list(inputs.keys())
        self.input_ops = nn.ModuleList(list(inputs.values()))
        self.middle = middle
        self.output_keys = list(outputs.keys())
        self.output_ops = nn.ModuleList(list(outputs.values()))

    def forward(self, feature_dict: dict[str, torch.Tensor]) -> dict[str, torch.Tensor]:
        feats = [op(feature_dict[key]) for key, op in zip(self.input_keys, self.input_ops)]
        feat = feats[0]
        for f in feats[1:]:
            feat = feat + f
        feat = self.middle(feat)
        for key, op in zip(self.output_keys, self.output_ops):
            feature_dict[key] = op(feat)
        return feature_dict


class EfficientViTBackbone(nn.Module):
    def __init__(
        self,
        width_list: list[int],
        depth_list: list[int],
        dim: int = 16,
        expand_ratio: float = 4.0,
        norm: str = "bn2d",
        act_func: str = "hswish",
    ) -> None:
        super().__init__()
        stem_ops: list[nn.Module] = [
            ConvLayer(3, width_list[0], stride=2, norm=norm, act_func=act_func)
        ]
        for _ in range(depth_list[0]):
            block = DSConv(
                width_list[0], width_list[0], stride=1,
                use_bias=False, norm=norm, act_func=(act_func, None),
            )
            stem_ops.append(ResidualBlock(block, IdentityLayer()))
        in_ch = width_list[0]
        self.input_stem = OpSequential(stem_ops)

        stages = []
        for w, d in zip(width_list[1:3], depth_list[1:3]):
            stage: list[nn.Module] = []
            for i in range(d):
                stride = 2 if i == 0 else 1
                block = MBConv(
                    in_ch, w, stride=stride, expand_ratio=expand_ratio,
                    use_bias=False, norm=norm, act_func=(act_func, act_func, None),
                )
                stage.append(ResidualBlock(block, IdentityLayer() if stride == 1 else None))
                in_ch = w
            stages.append(OpSequential(stage))

        for w, d in zip(width_list[3:], depth_list[3:]):
            stage = []
            block = MBConv(
                in_ch, w, stride=2, expand_ratio=expand_ratio,
                use_bias=(True, True, False), norm=(None, None, norm), act_func=(act_func, act_func, None),
            )
            stage.append(ResidualBlock(block, None))
            in_ch = w
            for _ in range(d):
                stage.append(EfficientViTBlock(in_ch, dim=dim, expand_ratio=expand_ratio, norm=norm, act_func=act_func))
            stages.append(OpSequential(stage))
        self.stages = nn.ModuleList(stages)

    def forward(self, x: torch.Tensor) -> dict[str, torch.Tensor]:
        out = {"input": x}
        x = self.input_stem(x)
        out["stage0"] = x
        for idx, stage in enumerate(self.stages, 1):
            x = stage(x)
            out[f"stage{idx}"] = x
        out["stage_final"] = x
        return out


class SegHead(DAGBlock):
    def __init__(
        self,
        fid_list: list[str],
        in_channel_list: list[int],
        stride_list: list[int],
        head_stride: int,
        head_width: int,
        head_depth: int,
        expand_ratio: float,
        n_classes: int,
        norm: str = "bn2d",
        act_func: str = "hswish",
    ) -> None:
        inputs = {}
        for fid, in_ch, stride in zip(fid_list, in_channel_list, stride_list):
            factor = stride // head_stride
            if factor == 1:
                inputs[fid] = ConvLayer(in_ch, head_width, 1, norm=norm, act_func=None)
            else:
                inputs[fid] = OpSequential(
                    [ConvLayer(in_ch, head_width, 1, norm=norm, act_func=None), UpSampleLayer(factor=factor)]
                )
        middle = []
        for _ in range(head_depth):
            block = MBConv(
                head_width, head_width, expand_ratio=expand_ratio,
                use_bias=False, norm=norm, act_func=(act_func, act_func, None),
            )
            middle.append(ResidualBlock(block, IdentityLayer()))
        middle_seq = OpSequential(middle)
        outputs = {
            "segout": OpSequential(
                [ConvLayer(head_width, n_classes, 1, use_bias=True, norm=None, act_func=None)]
            )
        }
        super().__init__(inputs, middle_seq, outputs)


class EfficientViTSeg(nn.Module):
    def __init__(self, backbone: EfficientViTBackbone, head: SegHead) -> None:
        super().__init__()
        self.backbone = backbone
        self.head = head

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        feats = self.backbone(x)
        feats = self.head(feats)
        return feats["segout"]


def build_efficientvit_b1_ade20k(weight_path: str) -> EfficientViTSeg:
    backbone = EfficientViTBackbone(width_list=[16, 32, 64, 128, 256], depth_list=[1, 2, 3, 3, 4], dim=16)
    head = SegHead(
        fid_list=["stage4", "stage3", "stage2"],
        in_channel_list=[256, 128, 64],
        stride_list=[32, 16, 8],
        head_stride=8,
        head_width=64,
        head_depth=3,
        expand_ratio=4.0,
        n_classes=150,
    )
    model = EfficientViTSeg(backbone, head)
    ckpt = torch.load(weight_path, map_location="cpu", weights_only=False)
    sd = ckpt.get("state_dict", ckpt)
    model.load_state_dict(sd, strict=True)
    model.eval()
    return model
