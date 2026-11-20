# YOLOE 固定版本

更新时间：2026-11-16

| 组件 | 固定版本/文件 | SHA-256 |
|---|---|---|
| Ultralytics | `8.4.215` | 由 `graspnet/environment.yml` 固定 |
| YOLOE Large Seg | `models/yoloe-26l-seg.pt` | `a612d2d505f24e14d87ec82d688b823b6cb600646664f16125ce6c84ce360da9` |
| MobileCLIP text encoder | `models/mobileclip2_b.ts` | `35d7f213e4d75f38514e4656ad3cb91158bd33e3805d8ac349f23b186f66982f` |
| Ultralytics CLIP | commit `7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40` | 由环境清单固定 |

权重由本机旧版 `rebot_grasp` 对照项目迁移并经过校验。二进制权重不提交 Git；
新机器部署时需单独复制到 `models/`，并用本页校验和验证。
