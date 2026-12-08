"""把智元的 URDF + STL 抠成一个 glb，给 `/visual` 页面画车体用。

车上有 `/home/agi/app/share/genie_robot_description`（692MB，1191 个 STL）。全下
来没意义，这里只下**目标 URDF 里引用的、非 convex/** 的那些（G2_t2v2_crsB 是 36 个）。

用法（密码走环境变量，不写在命令行里，否则会留在 shell history / ps 里）：

    export AGIBOT_PASS=...
    python3 scripts/urdf_to_glb.py \
        --host 192.168.135.44 --user agi \
        --urdf urdf/G2_t2v2_crsB/G2_t2v2_crsB_longqi_jingmi_suction.urdf \
        --out navigation/agibot_runtime/web/robot.glb

    # 已经手动把 genie_robot_description 拉到本地了，就跳过网络
    python3 scripts/urdf_to_glb.py --src-dir /path/to/genie_robot_description \
        --urdf urdf/G2_t2v2_crsB/G2_t2v2_crsB_dahuan.urdf --out .../robot.glb

坐标：**原样保留 URDF 的 x前/y左/z上**，不做 glTF 惯例的轴变换。页面里相机
`up=(0,0,1)`，所以加载后不用再转 —— 转了反而躺倒。
"""
import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

REMOTE_ROOT = "/home/agi/app/share/genie_robot_description"
PKG_PREFIX = "package://genie_robot_description/"


# ---------------------------------------------------------------- 拉文件
def fetch(host, user, password, urdf_rel, dest):
    """只拉目标 URDF 引用到的可见 mesh。返回本地根目录。"""
    import paramiko

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(host, username=user, password=password, timeout=15,
                   allow_agent=False, look_for_keys=False,
                   banner_timeout=30, auth_timeout=20)
    sftp = client.open_sftp()
    try:
        urdf_txt = _read_remote(sftp, "%s/%s" % (REMOTE_ROOT, urdf_rel))
        wanted = _mesh_paths(urdf_txt)
        total = 0
        for i, rel in enumerate(wanted, 1):
            remote = "%s/%s" % (REMOTE_ROOT, rel)
            local = os.path.join(dest, rel)
            os.makedirs(os.path.dirname(local), exist_ok=True)
            if not os.path.isfile(local):
                sftp.get(remote, local)
            size = os.path.getsize(local)
            total += size
            print("  [%2d/%d] %-56s %6.1f KB" % (i, len(wanted), rel, size / 1024))
        # URDF 本身也存一份，方便以后复查
        local_urdf = os.path.join(dest, urdf_rel)
        os.makedirs(os.path.dirname(local_urdf), exist_ok=True)
        with open(local_urdf, "w") as handle:
            handle.write(urdf_txt)
        print("共 %d 个 mesh，%.1f MB" % (len(wanted), total / 1048576))
        return dest
    finally:
        sftp.close()
        client.close()


def _read_remote(sftp, path):
    with sftp.open(path, "r") as handle:
        return handle.read().decode("utf-8", "replace")


def _mesh_paths(urdf_txt):
    """URDF 里所有可见 mesh 的相对路径（去掉 convex/ 碰撞体，去重、保序）。"""
    seen = []
    for name in re.findall(r'<mesh\s+filename="([^"]+)"', urdf_txt):
        rel = name[len(PKG_PREFIX):] if name.startswith(PKG_PREFIX) else name
        # convex/ 是碰撞用的简化凸包，画出来是套在零件外面的低模壳，必须剔掉
        if "/convex/" in rel or rel in seen:
            continue
        seen.append(rel)
    return seen


# ---------------------------------------------------------------- 解析 URDF
def _parse_origin(node):
    """<origin xyz="x y z" rpy="r p y"/> → 4×4。URDF 的 rpy 是 Rz·Ry·Rx。"""
    if node is None:
        return np.eye(4)
    origin = node.find("origin")
    if origin is None:
        return np.eye(4)
    xyz = [float(v) for v in (origin.get("xyz") or "0 0 0").split()]
    rpy = [float(v) for v in (origin.get("rpy") or "0 0 0").split()]
    mat = trimesh.transformations.euler_matrix(rpy[0], rpy[1], rpy[2], "sxyz")
    mat[:3, 3] = xyz
    return mat


def _mesh_scale(mesh_node):
    """`<mesh scale="0.001 0.001 0.001">` → 4×4。

    别小看这一句：夹爪那个 `base_link_visual.obj` 是**毫米**，带 scale=0.001；
    其余 STL 是米、不带 scale。漏掉它，整个模型会被一只 1081 米高的夹爪撑到
    包围盒爆炸 —— 页面里看着就是"车没了，只剩一条竖线"。
    """
    raw = (mesh_node.get("scale") or "").split()
    if len(raw) != 3:
        return np.eye(4)
    try:
        s = [float(v) for v in raw]
    except ValueError:
        return np.eye(4)
    if s == [1.0, 1.0, 1.0]:
        return np.eye(4)
    mat = np.eye(4)
    mat[0, 0], mat[1, 1], mat[2, 2] = s
    return mat


def _link_world_transforms(root):
    """从根 link 往下 DFS，累乘每个 joint 的 origin，得到每个 link 的世界变换。"""
    joints = {}
    children = set()
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        joints.setdefault(parent.get("link"), []).append((child.get("link"), _parse_origin(joint)))
        children.add(child.get("link"))

    links = {link.get("name") for link in root.findall("link")}
    roots = [name for name in links if name not in children] or ["base_link"]
    out = {}
    stack = [(name, np.eye(4)) for name in roots]
    while stack:
        name, mat = stack.pop()
        if name in out:      # URDF 理论上不会有环，真碰上就跳过
            continue
        out[name] = mat
        for child, offset in joints.get(name, []):
            stack.append((child, mat @ offset))
    return out


def build_glb(src_dir, urdf_rel, out_path, max_faces=None, links=None):
    """links: 只保留这些前缀开头的 link（None/空 = 全都要）。"""
    urdf_path = os.path.join(src_dir, urdf_rel)
    root = ET.parse(urdf_path).getroot()
    world = _link_world_transforms(root)
    prefixes = tuple(p for p in (links or []) if p)

    parts = []
    faces_total = 0
    missing = []
    kept_links = []
    for link in root.findall("link"):
        name = link.get("name")
        if prefixes and not name.startswith(prefixes):
            continue
        link_mat = world.get(name)
        if link_mat is None:
            continue
        before = len(parts)
        for visual in link.findall("visual"):
            mesh_node = visual.find("geometry/mesh")
            if mesh_node is None:
                continue
            filename = mesh_node.get("filename") or ""
            rel = filename[len(PKG_PREFIX):] if filename.startswith(PKG_PREFIX) else filename
            if "/convex/" in rel:
                continue
            path = os.path.join(src_dir, rel)
            if not os.path.isfile(path):
                missing.append(rel)
                continue
            try:
                # process=True 会合并重复顶点：STL 是三角面片格式，每个三角形都有
                # 自己的一份顶点，不合并的话 46 万面 = 近 140 万顶点、19MB；
                # 合并后同样的面只剩约 1/4 顶点，8MB 左右。**不影响面数，不会破面。**
                mesh = trimesh.load(path, force="mesh", process=True)
            except Exception as exc:
                print("  读不动 %s: %s" % (rel, exc))
                missing.append(rel)
                continue
            if mesh.is_empty or not len(mesh.faces):
                continue
            mesh.apply_transform(link_mat @ _parse_origin(visual) @ _mesh_scale(mesh_node))
            # 不设顶点色：页面里统一换成自己的材质，这里塞颜色反而要
            # face→vertex 转换（多一条 scipy 依赖，40MB STL 上还慢）。
            parts.append(mesh)
            faces_total += len(mesh.faces)
        if len(parts) > before:
            kept_links.append(name)

    if kept_links:
        print("保留 %d 个 link：%s" % (len(kept_links), ", ".join(kept_links)))

    if not parts:
        raise SystemExit("一个 mesh 都没读进来，检查 --src-dir / --urdf")
    if missing:
        print("⚠ 缺 %d 个 mesh（已跳过）：%s%s"
              % (len(missing), ", ".join(missing[:3]), " ..." if len(missing) > 3 else ""))

    print("合并 %d 个部件，%d 面" % (len(parts), faces_total))
    scene = trimesh.Scene(parts)

    if max_faces and faces_total > max_faces:
        ratio = max_faces / float(faces_total)
        print("面数超了，按 %.0f%% 简化" % (ratio * 100))
        simplified = []
        for part in parts:
            reduce = 1.0 - min(0.98, max(0.02, ratio))
            try:
                # trimesh 5.x 用 target_reduction（0~1 的**减少**比例），
                # 老版本是 face_count。两种都试，别为了一个版本差异崩掉整条流程。
                try:
                    simplified.append(part.simplify_quadric_decimation(target_reduction=reduce))
                except TypeError:
                    simplified.append(part.simplify_quadric_decimation(
                        face_count=max(50, int(len(part.faces) * ratio))))
            except Exception as exc:
                print("  简化失败，保留原样: %s" % exc)
                simplified.append(part)
        scene = trimesh.Scene(simplified)

    blob = scene.export(file_type="glb")
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    with open(out_path, "wb") as handle:
        handle.write(blob)
    print("写出 %s（%.1f MB）" % (out_path, len(blob) / 1048576))
    return out_path


def main(argv=None):
    parser = argparse.ArgumentParser(description="URDF + STL → 单个 glb（给 /visual 画车体）")
    parser.add_argument("--src-dir", help="本地已有的 genie_robot_description 根目录")
    parser.add_argument("--host", help="车 IP；不给 --src-dir 时必填")
    parser.add_argument("--user", default="agi")
    parser.add_argument("--urdf", required=True, help="相对 genie_robot_description 的 urdf 路径")
    parser.add_argument("--out", required=True, help="输出 glb 路径")
    parser.add_argument("--max-faces", type=int, default=0,
                        help="总面数上限，超过就抽稀；0 = 不抽稀（默认）。"
                             "抽稀会用二次误差简化，非水密 STL 上会**破面**（页面里就是一个个洞），"
                             "所以要小文件就靠 --links 少选零件，别靠抽稀")
    parser.add_argument("--links", default="",
                        help="只保留这些前缀开头的 link，逗号分隔。"
                             "例：--links base_link,body_link,chassis_ （只画底盘，不带手臂/头）")
    args = parser.parse_args(argv)

    if args.src_dir:
        src_dir = args.src_dir
    else:
        if not args.host:
            parser.error("要么给 --src-dir，要么给 --host")
        password = os.environ.get("AGIBOT_PASS")
        if not password:
            parser.error("从车上拉文件需要 export AGIBOT_PASS=...（不要写进命令行）")
        src_dir = os.path.join("/tmp", "genie_robot_description")
        print("从 %s 拉 mesh 到 %s" % (args.host, src_dir))
        fetch(args.host, args.user, password, args.urdf, src_dir)

    links = [v.strip() for v in (args.links or "").split(",") if v.strip()]
    return build_glb(src_dir, args.urdf, args.out, args.max_faces, links)


if __name__ == "__main__":
    sys.exit(main())
