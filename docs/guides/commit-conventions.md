# 提交信息规范

> 状态: 现役 | 适用平台: 通用 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

一个提交只讲一件自洽的事，文档与代码分开提交，不改写已推送历史。
完整开发与自动推送约束见 [AGENTS.md](../../AGENTS.md)。

## 格式

```text
fix(rdk): 修复相机超时后的旧目标失效

现象：相机不再产帧时，规划仍复用先前目标。
根因：失效只在新检测结果到达时判断。
改动：规划线程按源帧和姿态时间独立检查有效期。
验证：host 回放、无新结果与恢复测试通过；实际拔插未执行。

Verified: 通过 host 回归；未执行 X5 拔插
Touches: src, tests
Docs: docs/design/architecture.md
```

主题为 `<type>(<scope>): 中文主题`，≤50 字符、不加句号，不使用 wip、update 或“修改一下”。
类型只允许 `feat / fix / docs / refactor / perf / build / chore / release / revert / test`。
选择能定位主模块的一个 scope，跨模块范围在正文和 `Touches:` 说明。
现役常用 scope：`rdk / bpu / gimbal / auto_aim / calibration / config / tools / scripts / build / debug / docs`。
完整可解析词表以校验脚本为准，历史 scope 兼容不代表要恢复旧模块。

`fix`、跨模块、默认行为改变、协议/配置改变必须写清现象、根因、改动和验证。
实测数字带平台、输入、相机口径、模型和测量条件，不将模拟、编译或旧硬件数据当实机结论。
引用路径写仓库根相对；确需行号时写依据 commit。

## Footer

| Trailer | 用途 |
|---|---|
| `Closes:` | 关闭 issue，编号放这里，不塞进主题 |
| `Refs:` | 关联 issue、协议版本或决策 |
| `Verified:` | 通过 / 失败 / 未执行，按项目分别说明 |
| `Touches:` | 修改目录或模块 |
| `Docs:` | 长文档根相对路径 |
| `BREAKING CHANGE:` | 破坏性改变与迁移；主题同时带 `!` |

验证不确定时不能写“通过”。新增文档和字段不能代替硬件验收。

## 提交、同步、推送

1. 跑相关检查；文档至少 `python3 scripts/check-docs-refs.py --strict`，
   生产代码和交叉配置按部署范围跑 ABI 门禁。
2. 手动检查消息：`python3 scripts/check-commit-msg.py --strict <消息文件>`。
   可用 `git config core.hooksPath .githooks` 启用本机 hooks。
3. 提交后先 fetch；落后时只对本地未推送提交 rebase 或 merge，再跑受影响检查。
4. 只推当前工作分支已跟踪上游。并行 Agent 的提交与推送按串行资源协调。
5. 回报 SHA、上游分支、快进提交数、验证结果与未完成边界。

禁止在没有本次明确授权时 force push、改写远端历史、删远端分支、推 main、
绕过 hooks/签名，或提交构建产物、模型权重及凭据。
被 hook 拦下就修消息，不用 `--no-verify`。推送失败报告原始错误和状态，不反复重试或升级手段。
源码快照没有 `.git` 时不初始化替代历史，也不向猜测远端推送，明确报告受阻原因。
