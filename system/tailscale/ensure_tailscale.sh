#!/usr/bin/env bash
# Muse Pilot for N-BOX: Tailscale のログイン状態を /data に固定する
#
# 背景:
#   本体の Tailscale は公式スクリプトでシステム領域へ導入された。
#   openpilot の更新（ツリー差し替え＋再起動）のたびにログイン状態が
#   失われ「Logged out」に戻ることが実測されている（2026-12-02）。
#   一方 /data はツリー差し替えの対象外で残り続ける。
#
# 対処:
#   tailscaled の状態ディレクトリ（標準: /var/lib/tailscale）を
#   /data/tailscale へのシンボリックリンクに置き換え、状態の実体を
#   /data 側へ移す。以後はツリー差し替えをまたいでも状態が残る。
#
# 注意:
#   - 起動を絶対に止めない（常に exit 0、失敗はログのみ）。
#   - 認証（tailscale up）は行わない。本人の操作に残す。
#   - 既存の状態ファイルが /data 側より新しければ、切り替え前に写す。
#   - 元のディレクトリは消さず、初回は退避名へ移すだけにする。

STATE_ON_DATA="/data/tailscale"
DEFAULT_STATE_DIR="/var/lib/tailscale"
BACKUP_DIR="/var/lib/tailscale.pre-muse-pilot"
LOG_FILE="/data/tailscale/ensure.log"

log() {
  echo "[$(date '+%Y-%m-%d %H:%M:%S')] $*" >> "$LOG_FILE" 2>/dev/null || true
}

main() {
  # tailscaled が無い環境（PC での開発等）では何もしない
  if ! command -v tailscaled >/dev/null 2>&1; then
    return 0
  fi

  mkdir -p "$STATE_ON_DATA" 2>/dev/null || sudo mkdir -p "$STATE_ON_DATA" || return 0

  # 既存状態の救出: 実ディレクトリに状態があり、/data 側より新しければ写す
  if [ -d "$DEFAULT_STATE_DIR" ] && [ ! -L "$DEFAULT_STATE_DIR" ] && [ -f "$DEFAULT_STATE_DIR/tailscaled.state" ]; then
    sudo cp -a -u "$DEFAULT_STATE_DIR/tailscaled.state" "$STATE_ON_DATA/tailscaled.state" || return 0
    log "状態ファイルを /data 側へ同期（新しい方を採用）"
  fi

  local changed=0

  if [ -L "$DEFAULT_STATE_DIR" ]; then
    # 既にリンク化済みなら、向き先が正しいかだけ確認する
    if [ "$(readlink "$DEFAULT_STATE_DIR")" != "$STATE_ON_DATA" ]; then
      sudo rm -f "$DEFAULT_STATE_DIR" || return 0
      sudo ln -s "$STATE_ON_DATA" "$DEFAULT_STATE_DIR" || return 0
      changed=1
      log "リンクの向き先を $STATE_ON_DATA へ修正"
    fi
  else
    # 初回: 元ディレクトリは消さずに退避してから、リンクへ置き換える
    if [ -d "$DEFAULT_STATE_DIR" ]; then
      if [ ! -e "$BACKUP_DIR" ]; then
        sudo mv "$DEFAULT_STATE_DIR" "$BACKUP_DIR" || return 0
        log "元の状態ディレクトリを $BACKUP_DIR へ退避"
      else
        # 退避済みなのに実ディレクトリが再出現した場合は、状態を救出済みなので除去する
        sudo rm -rf "$DEFAULT_STATE_DIR" || return 0
        log "再出現した元の状態ディレクトリを除去（退避済み・状態は救出済み）"
      fi
    fi
    sudo ln -s "$STATE_ON_DATA" "$DEFAULT_STATE_DIR" || return 0
    changed=1
    log "状態ディレクトリを $STATE_ON_DATA へのリンクへ切替"
  fi

  if [ "$changed" = "1" ]; then
    # 状態の読み先が変わったので、動いていれば読み直させる
    sudo systemctl restart tailscaled 2>/dev/null || sudo systemctl start tailscaled 2>/dev/null || true
    log "tailscaled を再起動（状態の切替を反映）"
  else
    if ! systemctl is-active --quiet tailscaled 2>/dev/null; then
      sudo systemctl start tailscaled 2>/dev/null || true
      log "tailscaled が止まっていたので起動"
    fi
  fi
  return 0
}

main || true
exit 0
