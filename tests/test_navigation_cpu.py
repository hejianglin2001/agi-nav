"""导航进程的核绑定（智元 G2 固定 1-2 核）。

现场踩过两种掉回 11-13 的情况：手敲 `python -m navigation`（落在 ssh 会话的
cgroup 里），以及仓库的 navigation.sh 是裸 nohup、一部署就把车上的
g2-cpu-exec 包装覆盖掉。这里锁住解析和"没配就不动"的边界。
"""
from navigation.app import _cpus_text, _parse_cpus, _pin_cpu


def test_parse_single_and_range():
    assert _parse_cpus("1-2") == [1, 2]
    assert _parse_cpus("1,2") == [1, 2]
    assert _parse_cpus("11-13") == [11, 12, 13]
    assert _parse_cpus(" 0, 2-3 ,8 ") == [0, 2, 3, 8]


def test_cpus_text_round_trip():
    assert _cpus_text([1, 2]) == "1-2"
    assert _cpus_text([0, 1, 2, 3, 8, 9, 10]) == "0-3,8-10"
    assert _cpus_text([5]) == "5"
    assert _cpus_text([]) == "-"


def test_pin_skips_when_not_configured():
    # 没配 agibot.cpu，或者不是智元适配器时，不动亲和性。
    _pin_cpu({"adapter": "agibot"})
    _pin_cpu({"adapter": "other", "agibot": {"cpu": ""}})
    _pin_cpu({"agibot": {"cpu": "1-2"}, "adapter": "other"})
