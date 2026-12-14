# MATLAB Space Program

基于 MATLAB App Designer 的交互式航天仿真平台。可以组装火箭、编辑轨道机动，也可以让自动驾驶执行从地球发射到月面着陆的任务。

## 启动

下载或克隆整个仓库，在 MATLAB 中将当前文件夹切换到包含 `matlab_space_program.mlapp` 的仓库根目录，运行

```matlab
msp.start()
```

运行环境为 MATLAB R2026b。默认场景需要 `config/`、`missions/` 和 `worlds/` 中的本地资源。要编辑界面，可在 App Designer 中打开 `matlab_space_program.mlapp`。

## 数据与贴图来源

- 天体初态取自 [JPL Horizons](https://ssd.jpl.nasa.gov/horizons/) 的 DE441 星历，地图轨迹由 [DE440](https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/planets/de440.bsp) 采样。蓝色幽灵一号历史轨迹与事件来自 [NASA PDS / JPL NAIF](https://naif.jpl.nasa.gov/pub/naif/pds/pds4/clps/clps_spice/spice_kernels/spk/) 和 [Firefly Aerospace](https://fireflyspace.com/news/blue-ghost-mission-1-live-updates/)。
- 地球贴图来自 Reto Stöckli 制作的 [NASA Blue Marble](https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-topography-bathymetry/)，陆地掩膜由 [Natural Earth](https://www.naturalearthdata.com/downloads/10m-physical-vectors/) 数据生成。
- 月球贴图来自 Ernie Wright 制作的 [NASA CGI Moon Kit](https://svs.gsfc.nasa.gov/4720/)，原始影像由 NASA/GSFC 和 Arizona State University 提供。
- 太阳、水星、金星、火星、木星、土星、天王星和海王星贴图来自 [Solar System Scope（INOVE）](https://www.solarsystemscope.com/textures/)，按 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 使用。贴图已缩放至 1536 × 768 像素并重新编码为 JPEG。
