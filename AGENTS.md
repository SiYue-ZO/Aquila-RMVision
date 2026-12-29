# Aquila 战队 RDK X5 装甲板自瞄开发约束

## 当前产品边界

只支持 RDK X5、BPU、海康 MV-CS016-10UC 与官方 6 mm 镜头，只保留装甲板任务。
生产入口 `standard_rdk`，运行配置 `configs/auto_aim.yaml`，Web 端口默认 8315。
开发机保留交叉编译与纯算法测试，不增加 x86 生产入口或 CPU 推理后端。

本轮不修改 MCU，不创建未经固件确认的线协议。运行要求 `planning_only: true`，
姿态源仅 `none/replay`；没有实际串口发送。模拟姿态必须明确标记，不能作为实测 IMU。

## 构建与验证

```bash
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
scripts/rdk-build.sh
python3 scripts/check-docs-refs.py --strict
```

1. 生产代码在开发机交叉编译，默认并发 `SP_JOBS=8`，建议启用 ccache。首次工具链、
   sysroot 与 SDK 准备见 `docs/operations/runbooks/rdk_cross_build.md`。
2. 改交叉编译配置、依赖、SDK 路径后，必须通过所有部署 ELF 的 ABI 门禁再部署。
   门禁覆盖 aarch64、符号版本、缺库与相对 RPATH；关键依据缺失不能标为通过。
   海康 MVS 的运行期传输层另用板端探针核验，`DT_NEEDED` 不是全部依赖。
3. 不涉及硬件的算法、像素、回放、Web 与故障测试在开发机执行；
   海康采集、BPU、VPU 和 USB 拔插恢复在 X5 验证，并如实记录未执行项。
4. 图像与姿态时间戳必须标明来源。相机采集线程只发布拥有数据的 RAW8；
   SDK 缓冲归还后不能继续引用原指针。Web/编码线程的图像操作遵守
   `docs/pitfalls/runtime_constraints.md` 中的串行与 TBB 纪律。
5. 不沿用旧相机标定。更改相机、镜头、ROI、尺寸、CFA 或翻转后，按
   `docs/operations/runbooks/calibration.md` 重新验证口径；不伪造标定参数。

## 文档留存

首次改代码前主动阅读 `docs/README.md`。文档唯一入口是该索引；根目录只放
`README.md / AGENTS.md / use.md / log.md` 等入口文件。
从跨代传承角度保留设计理由、硬件契约、验证条件与失败经验；删除旧文档前先提炼仍有效知识。
代码、注释和文档矛盾时以代码为准，并及时修正文档。

新文档按体裁归入 design/reference/guides/operations/runbooks/pitfalls，补入索引并添加：

```markdown
> 状态: 现役 | 适用平台: RDK X5 | 依据: commit <hash> | 最后核对: YYYY-MM-DD
```

源码快照没有 Git 时明确写无法核验 commit，不编 SHA。链接用当前文件相对路径；
正文与源码注释引用用仓库根相对 `docs/…`。移动、删除或改名后跑严格文档引用检查。

## 自动提交与推送

完成一个自洽工作单元后自动提交并推送，用户明确要求不提交或不推送时除外。
完整规范见 `docs/guides/commit-conventions.md`。

1. 先验证。能跑的检查必须完成，`Verified:` 使用通过/失败/未执行三态，
   实测数字必须注明平台、输入与条件。文档至少跑严格引用检查。
2. 按 `<type>(<scope>): 中文主题` 提交，主题 ≤50 字符、不加句号。
   类型限 `feat/fix/docs/refactor/perf/build/chore/release/revert/test`。
   `fix` 和跨模块改动写清现象、根因、改动与验证；文档和代码分开提交。
3. 推前 `git fetch`；若落后，只对本地未推送提交 rebase 或 merge，随后重跑相关验证。
   多 Agent 共用分支时把提交与推送作为串行资源协调。
4. 推到当前工作分支已跟踪的上游，不推 `main` 或其它非工作分支。
5. 回报 SHA、上游分支、推送快进提交数及验证边界。

除非用户对这一次明确要求，禁止 force push、改写已推送历史、删除远端分支、
绕过 hooks/签名、提交 build 产物/模型权重/凭据。被 hook 拦下要改提交信息，不能 `--no-verify`。
不确定是否生效时不能把 `Verified:` 写成通过。

推送失败只报告原始错误、`git status --short --branch` 和判断，不反复重试或改用更强手段。
冲突时停下说明文件和两边意图，不编造解法。
源码快照缺 `.git` 时先保全仓外副本，继续本地工作；不得新建替代历史或向猜测远端推送，
在回报中明确提交与推送受阻。
