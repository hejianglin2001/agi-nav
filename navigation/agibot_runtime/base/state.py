"""运行时状态：进程内单例，所有模块共享同一份对象。

约定：dict 只做原地修改（`.update` / `[k]=`），不要整体重新赋值，
否则别的模块手里还是旧对象。需要整体换掉的少数几个值（初始化句柄、
_mapping_active、_save_mark）统一放在这里，由改它的模块写 state.xxx。
"""
import threading

# ---------------------------------------------------------------- GDK 句柄
_ready = False
_init_error = ""
_pnc = None
_slam = None
_maps = None
# 底盘电源状态（电量/电压/温度）只在 Robot 上，Slam/Pnc 都没有。
_robot = None
_bus = None
_map_pub = None
_loc_pub = None
_cloud_pub = None

# ---------------------------------------------------------------- 全局锁
# _lock：所有 GDK 调用串行；_live_lock：odom/栅格回调与读取之间
# _teleop_lock：遥控 twist 的高频路径单独一把锁。twist 每 50ms 一发，如果和
# 80ms 一次的 /api/state 轮询抢 _lock，排一次队就超过看门狗时限被自动刹车，
# 体感就是"一顿一顿"。
_lock = threading.Lock()
_live_lock = threading.Lock()
_teleop_lock = threading.Lock()

# ---------------------------------------------------------------- 位姿 / 定位
_live = {"png": b"", "at": 0.0, "meta": None}
# 保存后常会停定位/odom 跳原点。keep=真时跟里程计增量；没里程计才用遥控推算。
_keep = {"on": False}
_drive = {"on": False, "x": 0.0, "y": 0.0, "yaw": 0.0, "at": 0.0}
_odom_bridge = {
    "on": False,
    "ox": 0.0,
    "oy": 0.0,
    "oyaw": 0.0,
    "px": 0.0,
    "py": 0.0,
    "pyaw": 0.0,
    "last": None,
}
_curr_cache = {"at": 0.0, "pose": None}
# 定位可用性：带滞回的开关，None 表示还没定过（第一帧直接采纳官方状态）。
_loc_hold = {"on": None, "since": 0.0}
# 最后一次可信的地图系位姿。定位丢失后冻在这里（官方平板也是"显示需要重定位"，
# 不会拿里程计凑一个看起来还在动的假位姿）。
_last_good = {"at": 0.0, "x": 0.0, "y": 0.0, "yaw": 0.0}
# get_curr_pose 是否可信：它该跟着里程计一起动，纹丝不动就是上一张图的残留。
_curr_live = {"on": False, "x": 0.0, "y": 0.0, "ox": 0.0, "oy": 0.0, "stale_at": 0.0}
# 定位漂移统计：车静止时位姿却在跑，一帧一帧看不出来，攒起来才知道。
# settle_base/settle_at 是"跳变后是否已收敛"的基准点（见 frames._drift_settled）。
_drift = {"n": 0, "log_at": 0.0, "settle_base": None, "settle_at": 0.0}
# 被挡住时的后台重试（见 motion/navigation._retry_send_dead）。
# 放这里而不是放 navigation：chassis._nav_stop 要能把它停掉，而 chassis 不能
# 反过来 import navigation（会循环）。gen 一变，在跑的重试线程自己就退出。
#
# done：重试线程**退出时**置 True（正常发出去 / 次超限 / 预算用完 / 被停）。
# 搬进 nav 时新加的：nav 的 goto 合同要求阻塞到明确终态，适配器不能靠解析
# _arrive["note"] 里那句中文来判断"重试是不是已经放弃了"，所以这里给个干净信号。
_retry = {"gen": 0, "tries": 0, "why": "", "done": True}
# 定位成功过一次之后，就再也不退回"里程计取逆"那套近似坐标（它会飘出图外）。
_localized_once = {"on": False}

# odom → 地图系 的标定：重定位成功时用 get_curr_pose（地图系）和 /slam/odom 对齐。
_cal = {"ok": False, "rot": 0.0, "tx": 0.0, "ty": 0.0, "at": 0.0, "src": "none"}
# 学标定只能串行、限频：/api/state 每秒轮询多次，不能每次轮询都起线程抢 GDK。
_cal_try = {"at": 0.0, "busy": False}

# 建图栅格和 /slam/odom 是同向还是镜像：拿栅格自己记的轨迹点当基准实测。
_mapping_sign = {"v": 1.0, "src": "default"}
_mark_cache = {"at": 0.0, "value": None}
_mapping_active = False
# 本次建图的开始时刻：栅格文件只有停建图后才重写，用它判断读到的是不是本次的。
_mapping_start = 0.0
_save_mark = None
_mirror = {"on": False, "x": 0.0, "y": 0.0}
_map_origin = {"on": False, "x": 0.0, "y": 0.0}
_goal_tol_restored = False

# ---------------------------------------------------------------- 遥控 / 任务
_teleop = {"enabled": False, "last": 0.0, "moving": False}
_task_cache = {"at": 0.0, "value": {"id": 0, "state": 0, "type": 0, "message": ""}}
_slam_cache = {"at": 0.0, "value": 2}

# ---------------------------------------------------------------- 地图 / 点位
_png_cache = {}
_maps_cache = {"at": 0.0, "value": None}
_grid_cache = {"key": None, "at": 0.0, "grid": None}
_point_frames = {}
_nav_speed = {"vx": 0.4}
# 二次微调总开关。运行时值，网页一拨立即生效（不像限速要重启导航）。
# 默认取 config.MICRO_ENABLED，启动后由 tuning._load_micro() 用存盘值覆盖。
_micro = {"on": True}
# 导航模式：普通（厂家 normal_navi，带避障）/ 高精度（不避障，末端精确对位）。
# 只影响去点走哪条链路，普通链路保持原样不动。
_nav_mode = {"precision": False, "restored": False}
# restored：启动时从 nav_mode.json 恢复完上次的模式没有。续定位必须等它为 True，
# 否则会按「普通模式」去续，白白把「没有普通基线」当成结论记下来。
# 高精度点位要按 id 逐个问 GDK，很慢，缓存一会儿。
_hd_points = {"at": 0.0, "value": None}

# ---------------------------------------------------------------- 高精度（HD）那套
# HD 是 tagloc 进程管的另一套话题（/hd_slam、/hd_map），跟普通的 Map/Slam 没交集。
# 地图、引导点、位姿都缓在这里，/api/state 只读这些，不碰 GDK。
_hd_map = {"at": 0.0, "value": None}
_hd_map_pub = None
_hd_maps = {"at": 0.0, "value": None}
_hd_maps_pub = None
_hd_cloud = {"points": [], "at": 0.0}
_hd_cloud_grid = {"w": 0.0, "h": 0.0, "at": 0.0}   # 点云栅格尺寸（下标原点在正中）
_hd_cloud_on = False        # 我们有没有请求过 tagloc 推点云（建图时必须关）
_hd_map_upd_pub = None      # /hd_map/update_map_req，写高精度图（加/改点）
_hd_cloud_png = {"v": None, "at": 0.0, "n": -1}
_hd_cloud_pub = None
_hd_pose = {"ok": False, "x": 0.0, "y": 0.0, "yaw": 0.0, "at": 0.0}
_hd_png = {"v": None}
_hd_loc_pub = None
_hd_reloc = {"uuid": "", "result": None, "reason": "", "at": 0.0}
# 这一轮 tagloc 会话里到底定没定上位。
# 为什么不能只看 hd_pose.ok：tagloc 没重定位成功时也会照常回位姿，值是 (0,0) 附近的
# 原点（现场看到 -0.002, 0.000 / -0.02°），界面就误报「高精度定位有效」。
# 所以单独记一个「重定位应答成功过」的标记，tagloc 重启 / 建图 / 切图都把它清掉。
_hd_localized = {"ok": False, "at": 0.0, "map_id": None}
# 开机续定位：程序起来后用上次存的位姿补一次重定位，**整个进程只补这一次**。
# 不做周期性自动重定位（现场要求：模式和位置都由人确认，机器不许自己反复猜）。
_hd_resume = {"done": False, "at": 0.0, "sent_at": 0.0, "tries": 0, "note": ""}
_hd_mapping_rsp = {"result": None, "reason": "", "at": 0.0}
_hd_record_rsp = {"result": None, "reason": "", "at": 0.0}
_hd_mapping_pub = None
_hd_rec_pub = None
_hd_alive = {"at": 0.0}
_hd_beat = {"at": 0.0, "alive": False}
_hd_loc_pub = None
_hd_loc_stop_pub = None
_hd_loc_task_pub = None
_hd_loc_rsp = {"request_id": 0, "result": None, "code": None, "state": None,
               "message": "", "at": 0.0}
# HD 建图：data 语义是现场反推出来的（见 hd_mapping 注释），状态只能自己维护。
_hd_mapping = {"active": False, "points": 0, "saved_at": 0.0, "note": "",
               "probe": 0.0, "started_at": 0.0}
# tagloc 状态机模式（Mapping / Global Loc …），从它自己的日志读，见 hdslam._tagloc_mode
_hd_mode = {"value": "", "at": 0.0}

# ---------------------------------------------------------------- 重定位 / 点云
_reloc = {"uuid": "", "result": None, "reason": "", "at": 0.0, "sent": 0.0}
_cloud = {"points": [], "at": 0.0, "kick": 0.0}
# 我们有没有请求厂家推点云。**厂家收到 `/slam/global_loc_request`（重定位）后会停掉
# `/slam/2D_cloud`，而且不会自己恢复**——现场 10:45 和 11:31 两次 reloc 都是发了就断，
# 直到重新发一次 cloud start 才回来。所以要把这个意图记下来，断流时补发。
_cloud_on = False
# 普通点云的栅格尺寸。实测 /slam/2D_cloud 的 header 是 base_link，channels 里给
# width/height（实测 800x800），点和高精度那套同一个协议：**本地栅格下标，原点在正中**。
# 以前把 channels 丢了，前端只能拿「点云质心」当原点，质心随环境变，所以永远偏。
_cloud_grid = {"w": 0.0, "h": 0.0, "at": 0.0}

# 车体碰撞球的**实测**最大半径（/pnc/robot_sphere_set）。
# 这是判断 inflation_factor 有没有生效的地面真相：实测 factor 1.0 → 0.362m，
# 1.4 → 0.506m，正好 1.4 倍。配置文件里的 max_radius 是上限，不是实际球径。
_sphere = {"r": 0.0, "n": 0, "at": 0.0}

# ---------------------------------------------------------------- 到点监控
_arrive = {"gen": 0, "goal": None, "note": "", "at": 0.0, "result": None}
