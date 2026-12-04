#!/bin/bash
# 다른 PC 로 옮길 파일 하나 만들기: scara_cell (시험 기록 포함) + scara_description -> 자동 압축 해제 파일 (.run)
#   bash ~/scara_cell/tools/make_bundle.sh            # -> ~/scara_bundle_<날짜>.run
#   bash ~/scara_cell/tools/make_bundle.sh --no-logs  # 시험 기록(test_logs) 빼고 (작게)
# 새 PC 에서:  bash scara_bundle_<날짜>.run     (홈 폴더에 풀고 설치·확인까지. 다른 곳에 풀려면 SCARA_DEST=<폴더>)
set -e
CELL="$(cd "$(dirname "$0")/.." && pwd)"
BASE="$(dirname "$CELL")"
STAMP=$(date +%Y%m%d)
OUT="$HOME/scara_bundle_${STAMP}.run"
EX=(--exclude='__pycache__' --exclude='*.pyc')
[ "${1:-}" = "--no-logs" ] && EX+=(--exclude='scara_cell/test_logs') && OUT="$HOME/scara_bundle_${STAMP}_nologs.run"
cat > "$OUT" <<'HEAD'
#!/bin/bash
# SCARA 셀 옮기기 파일. 실행: bash 이_파일.run   (풀 곳: 홈 폴더, 바꾸려면 SCARA_DEST=<폴더> bash 이_파일.run)
set -e
DEST="${SCARA_DEST:-$HOME}"
mkdir -p "$DEST"
STAMP=$(date +%Y%m%d_%H%M%S)
for d in scara_cell scara_description; do
  if [ -e "$DEST/$d" ]; then mv "$DEST/$d" "$DEST/${d}.bak_$STAMP"; echo "[풀기] 이미 있던 $DEST/$d -> ${d}.bak_$STAMP 로 옮겨 둠"; fi
done
LINE=$(awk '/^__ARCHIVE_BELOW__$/{print NR + 1; exit}' "$0")
echo "[풀기] $DEST 에 푸는 중..."
tail -n +"$LINE" "$0" | tar xz -C "$DEST"
echo "[풀기] 완료: $DEST/scara_cell, $DEST/scara_description"
exec bash "$DEST/scara_cell/tools/install_on_new_pc.sh" "$@"
__ARCHIVE_BELOW__
HEAD
tar czf - -C "$BASE" "${EX[@]}" scara_cell scara_description >> "$OUT"
chmod +x "$OUT"
sha256sum "$OUT" > "$OUT.sha256"
echo "만듦: $OUT ($(du -h "$OUT" | cut -f1)), 지문: $OUT.sha256"
