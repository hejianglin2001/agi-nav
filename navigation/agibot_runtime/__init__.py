"""智元（AgiBot GDK）运行时：搬自 nav_hmi 的 navhmi 包，只改路径和上游接口。

分层（下层不依赖上层，同级之间只允许「底座 ← 上座」的单向依赖）：

    config.py          参数（config/agibot.yaml）
    base/              基础设施，谁都能用
        state          运行时状态（进程内单例）
        trace          流水日志
        geometry       纯几何换算
        pngcodec       PNG 编解码
    pose/              位姿与定位
        frames         里程计 / curr / 标定 / 位姿合成  ← 坐标的唯一出口
        localize       重定位与点云预览
        hdslam         高精度（tagloc）建图与地图
    map/               地图与点位
        points         点位坐标系与地图库写入
        maps           地图列表 / 详情 / 底图 / 实时栅格
        mapping        普通建图流程
        hdmap_admin    高精度地图库的增删改查
    motion/            运动控制
        tuning         导航参数文件改写、限速
        avoid          避障参数开关
        chassis        遥控与底盘任务
        navigation     去点与到点监控（含二次微调）
    runtime            GDK 初始化、全局锁、DDS 订阅
    api                厂家网页（8877）调用的公开接口
    core               兼容聚合层（把各模块名字收在一起给网页层用）
    webapp             厂家网页 8877 的 HTTP 装配（和 nav 同进程）

上游接口（8001）由 nav 的 NavigationService 提供，这里的 `api_v1` 没有搬过来。
入口不是独立进程：由 `adapters/agibot.py` 在 nav 进程里懒加载，网页由
`navigation/app.py` 在 `adapter=agibot` 时同进程拉起。
"""
