# THUBO I_35 参考资产

来源：[THUBO_rl_mjlab · rainbow2/i35-training · 4704a23](https://github.com/DME-THUBO/THUBO_rl_mjlab/tree/4704a230daf5afd051b7b899ae700a986fa475a9/models/RAINBOW2)。入口为 `RAINBOW_v2.xml`，`meshes/` 保持上游相对路径。

上游模型为 I33 底模，使用 I30 骨盆与 I35 左右髋部外观网格（L1/R1）；质量与惯量仍为 I33 估计值，不等同于完整 I35 装配。

已用本地 MuJoCo 3.11.0 加载：17 个网格、12 个驱动器。
