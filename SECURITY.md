# 安全约定：禁止提交凭据

本仓库的任何提交（含分支与历史记录）都**不得**包含以下内容：

| 类型 | 示例 |
| --- | --- |
| SSH 私钥 | `id_rsa`、`id_ed25519`、`id_ecdsa`、`*.ppk` |
| 证书与密钥容器 | `*.pem`、`*.key`、`*.p12`、`*.pfx`、`*.jks` |
| 环境变量与配置 | `.env`、`.env.*`、`secrets.json`、`credentials.json` |
| 访问令牌 | GitHub PAT、云厂商 AK/SK、API Key、MQTT / 数据库口令 |
| 个人敏感信息 | 含真实学号、身份证号、住址的配置与截图 |

对应规则已写入 `.gitignore`。但请注意：**`.gitignore` 只对尚未被跟踪的文件生效**，已被提交过的文件会一直被跟踪，不要指望它兜底。

## 提交前自检

```bash
git status
git diff --cached --name-only | grep -Ei 'key|pem|env|secret|token|credential|passwd'
```

## 万一误提交了

1. **先轮换凭据**：改口令、吊销 Key、重置 Token。删文件救不回已经外泄的内容，这一步最关键。
2. 再清理历史：`git filter-repo --path <文件路径> --invert-paths`
3. 强制推送，并通知所有协作者重新克隆。
4. 公开仓库还需联系 GitHub Support 清理缓存与 Fork 副本。

---

*本文件为仓库统一安全约定，可跨仓库同步维护。*
