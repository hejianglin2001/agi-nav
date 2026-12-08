# 智元导航

从 `nav` 拆出的智元（AgiBot）一份，只含 8001 和智元运行时。`nav` 仓库本身不动，那边仍是各厂家合在一起的完整代码。

这边改过的文件不会自动回到 `nav`。日常开发还是改 `nav`，需要对外给这份时再同步。

```bash
pip install -r requirements.txt
bash navigation.sh start
```

配置是 `config/navigation.json`，适配器固定 `agibot`。
