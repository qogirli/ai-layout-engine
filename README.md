# ai-layout-engine

AI 自动布局引擎（KiCad 流程），只放代码；板子数据在私有仓库，由 GitHub Actions 用部署密钥拉取，结果推回私有仓库。

- `stage2_cpsat/`：CP-SAT 分区布局（`module_place.py`，多边形分区、梯形相线带、出线环、间距、固定件）、应用到 KiCad 板（`apply_placement.py`）、输入区方案试解（`pick_floorplan.py`）
- `stage2_kicad/`：层叠、网络类规则、地平面、Freerouting DSN/SES 转换
- `stage3_pi/`：大电流铜皮布线（`power_trunks.py`，F/B/双层并联三态 + PathFinder 协商）、先铜皮后布局循环（`trunk_first_loop.py`）、铜皮回灌为布局禁区（`trunk_feedback.py`）、铜皮和 3×3 过孔阵列写入 KiCad（`apply_trunks.py`）、直流 PI 仿真（`dc_pi_sim.py`）
- `pipeline/run_trunk_first.sh`：一条输入区方案的完整流水线（Linux）
- `.github/workflows/trunk-first.yml`：手动触发，每个方案一台机器并行跑

公开仓库的 Actions 日志是公开的：脚本只打印阶段名和时间，求解输出全部写进私有仓库里的日志文件。
