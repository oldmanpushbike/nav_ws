#!/bin/bash
# 用 gh 的 token 走 HTTPS 推送，绕过有密码的 SSH 私钥
set -e
cd "$(dirname "$0")/.."
TOKEN=$(gh auth token 2>/dev/null)
if [ -z "$TOKEN" ]; then
  echo "未取到 gh token，先执行 gh auth login" >&2
  exit 1
fi
URL=$(git remote get-url origin | sed -E 's#(git@github\.com:|https://github\.com/)#https://github.com/#; s#\.git$##')
BRANCH="${1:-$(git branch --show-current)}"
echo "推送到 $URL ($BRANCH)"
git -c credential.helper= push "https://${TOKEN}@github.com/${URL#https://github.com/}.git" "HEAD:${BRANCH}"
