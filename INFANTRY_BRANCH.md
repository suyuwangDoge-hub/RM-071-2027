# 本分支：T75 步兵新版

本分支是 **RM-071-2027** 仓库中的 **T75 步兵（Infantry）新版** 代码，使用新版 aimer（`ArmorLock` + 5° 切换余量），不是哨兵代码。

- 旧版分支：`infantry-old`
- T75 代码路径：`debug-x86/071_vision_27-x86-c2T75`
- 新版最后确认 live offset：`Yaw +0.35° / Pitch -8.4°`
- 静态源码/YAML 仍是 `Yaw 1.1 / Pitch -6.35`，上下电后不会保留最后 live 值

新旧差异、最后调参和矩阵说明见根目录 `T75_INFANTRY_VERSIONS.md`。
