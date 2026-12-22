#!/bin/sh
# Back up, program and restore the nRF52840 of a Geniatech GTW360 over SWD,
# with an ST-Link and OpenOCD 0.11 or newer. The guide:
# https://faronov.github.io/zigbee-rs/platform-guides/gtw360.html
#
# Nothing is erased before everything the step needs has been checked.

usage() {
    cat <<'EOF'
sh gtw360-swd.sh backup
    Read the flash and the UICR twice into a new directory and check them.
sh gtw360-swd.sh install FILE.hex BACKUP_DIR      [--sha256 HASH]
sh gtw360-swd.sh install FILE.hex --accept-loss   [--sha256 HASH]
    Erase the whole chip and program FILE.hex. Needs a good backup, or the
    explicit statement that what is on the chip now may be lost.
sh gtw360-swd.sh update FILE.hex                  [--sha256 HASH]
    Program a newer image over one that `install` wrote; keeps the network.
sh gtw360-swd.sh restore BACKUP_DIR
    Erase the whole chip and write the backup back.
sh gtw360-swd.sh unlock-and-install FILE.hex --accept-loss [--sha256 HASH]
    Only for a chip whose readback protection is on: it cannot be backed up,
    and unlocking destroys what is on it.

The SHA-256 of FILE.hex is taken from SHA256SUMS next to it, or from --sha256.
Environment: OPENOCD (program), INTERFACE (OpenOCD's interface file, instead
of interface/stlink.cfg; for unlock-and-install with an OpenOCD newer than
0.12 set INTERFACE=interface/stlink.cfg).
EOF
}

OPENOCD=${OPENOCD:-openocd}
FLASH_SIZE=1048576
UICR_SIZE=776
WORK=''
ERASED=no

cleanup() { [ -z "$WORK" ] || rm -rf "$WORK"; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

die() {
    echo "STOP: $*" >&2
    if [ "$ERASED" = no ]; then
        echo "Nothing was erased or written." >&2
    else
        echo "The chip may be erased or incomplete. Check the wiring and run the same command again." >&2
    fi
    exit 1
}

make_work() { WORK=$(mktemp -d) && [ -d "$WORK" ] || die "no temporary directory"; }

sha256() {
    if command -v sha256sum >/dev/null 2>&1; then sha256sum <"$1" | cut -c1-64
    else shasum -a 256 <"$1" | cut -c1-64; fi
}

size() { wc -c <"$1" | tr -d ' '; }

is_hash() {
    [ ${#1} -eq 64 ] || return 1
    case $1 in *[!0-9a-fA-F]*) return 1 ;; esac
}

lower() { printf '%s' "$1" | tr A-F a-f; }

# openocd LOG COMMAND...: runs in $WORK, shows the output, returns its status.
# OpenOCD stops at the first command that fails.
run_openocd() {
    log=$1
    shift
    (cd "$WORK" && "$OPENOCD" "$@") >"$log" 2>&1
    status=$?
    cat "$log"
    return $status
}

swd() {
    log=$1
    shift
    run_openocd "$log" -f "${INTERFACE:-interface/stlink.cfg}" -f target/nrf52.cfg -c "init" -c "reset halt" "$@" \
        -c "reset run" -c "exit"
}

# word LOG ADDRESS: the first word `mdw` printed for it.
word() { sed -n "s/^$2: *\([0-9a-fA-F]\{8\}\).*/\1/p" "$1" | head -n 1; }

READ_IDENTITY_1="mdw 0x10000100 5"
READ_IDENTITY_2="mdw 0x40000640"
READ_IDENTITY_3="mdw 0x10001304"

# The chip answers and is an nRF52840. Reads only.
check_chip() {
    echo "Looking at the chip ..."
    swd "$WORK/chip.log" -c "$READ_IDENTITY_1" -c "$READ_IDENTITY_2" -c "$READ_IDENTITY_3" ||
        die "OpenOCD cannot read the chip: wiring, the ST-Link in use elsewhere, or the readback protection (see the guide)"
    [ "$(word "$WORK/chip.log" 0x10000100)" = 00052840 ] || die "this is not an nRF52840"
}

# check_backup DIR: complete, readable, both copies the same, not blank, and
# unchanged since it was made.
check_backup() {
    [ -n "$1" ] || die "no backup directory given"
    [ -d "$1" ] || die "no such backup directory: $1"
    for f in flash-1.bin flash-2.bin uicr-1.bin uicr-2.bin; do
        [ -f "$1/$f" ] && [ -r "$1/$f" ] || die "$1/$f is missing or not readable"
    done
    for f in flash-1.bin flash-2.bin; do
        [ "$(size "$1/$f")" = $FLASH_SIZE ] || die "$1/$f has not $FLASH_SIZE bytes"
    done
    for f in uicr-1.bin uicr-2.bin; do
        [ "$(size "$1/$f")" = $UICR_SIZE ] || die "$1/$f has not $UICR_SIZE bytes"
    done
    cmp "$1/flash-1.bin" "$1/flash-2.bin" || die "the two copies of the flash differ"
    cmp "$1/uicr-1.bin" "$1/uicr-2.bin" || die "the two copies of the UICR differ"
    # A firmware starts with its stack pointer, 0x20......; blank or locked
    # flash reads as FF or 00.
    [ "$(od -An -tx1 -j3 -N1 "$1/flash-1.bin" | tr -d ' \n')" = 20 ] || die "$1/flash-1.bin holds no firmware"
    # Written last, by a backup that went through.
    [ -f "$1/COMPLETE" ] && [ -r "$1/COMPLETE" ] || die "$1 is not a finished backup"
    [ "$(cat "$1/COMPLETE")" = "$(sha256 "$1/flash-1.bin") $(sha256 "$1/uicr-1.bin")" ] ||
        die "$1 has changed since the backup was made"
}

# The I/O voltage word of a UICR copy, as 8 hex digits.
saved_regout0() {
    set -- $(od -An -tx1 -j772 -N4 "$1")
    [ $# -eq 4 ] || die "the UICR copy cannot be read"
    echo "$4$3$2$1"
}

# check_hex FILE HASH: a verified copy in $WORK/image.hex.
check_hex() {
    [ -n "$1" ] || die "no .hex file given"
    [ -f "$1" ] && [ -r "$1" ] || die "no such file, or not readable: $1"
    expected=$2
    if [ -z "$expected" ]; then
        sums=$(dirname -- "$1")/SHA256SUMS
        [ -f "$sums" ] && [ -r "$sums" ] || die "no SHA256SUMS next to $1; give its hash with --sha256"
        expected=$(awk -v f="$(basename -- "$1")" '$2 == f || $2 == "*" f || $2 == "./" f { print $1; exit }' "$sums")
        [ -n "$expected" ] || die "$sums does not list $(basename -- "$1"); give its hash with --sha256"
    fi
    is_hash "$expected" || die "not a SHA-256: $expected"
    cp -- "$1" "$WORK/image.hex" || die "cannot copy $1"
    [ "$(sha256 "$WORK/image.hex")" = "$(lower "$expected")" ] || die "the SHA-256 of $1 is wrong: download it again"
    case $(head -c 1 "$WORK/image.hex") in :) ;; *) die "$1 is not an Intel HEX file" ;; esac
}

verified() { grep -q "^verified " "$1" || die "OpenOCD did not verify what it wrote"; }

backup() {
    dir=$PWD/gtw360-backup-$(date +%Y%m%d-%H%M%S)
    mkdir "$dir" || die "cannot create $dir"
    WORK=$dir.tmp
    mkdir "$WORK" || { WORK=''; die "cannot create $dir.tmp"; }
    check_chip
    echo "Reading flash and UICR twice; this takes a minute or two ..."
    swd "$dir/backup.log" -c "$READ_IDENTITY_1" -c "$READ_IDENTITY_2" -c "$READ_IDENTITY_3" \
        -c "dump_image flash-1.bin 0x00000000 0x100000" -c "dump_image uicr-1.bin 0x10001000 0x308" \
        -c "dump_image flash-2.bin 0x00000000 0x100000" -c "dump_image uicr-2.bin 0x10001000 0x308" ||
        die "OpenOCD failed: $dir is NOT a backup"
    for f in flash-1.bin flash-2.bin uicr-1.bin uicr-2.bin; do
        mv "$WORK/$f" "$dir/$f" || die "$f was not written: $dir is NOT a backup"
    done
    echo "$(sha256 "$dir/flash-1.bin") $(sha256 "$dir/uicr-1.bin")" >"$dir/COMPLETE" || die "cannot write to $dir"
    check_backup "$dir"
    chmod a-w "$dir"/*.bin "$dir/COMPLETE"
    echo
    echo "BACKUP OK: $(basename "$dir")"
}

# The verified $WORK/image.hex; the I/O voltage setting is put back.
install() {
    make_work
    check_hex "$FILE" "$HASH"
    if [ "$ACCEPT_LOSS" = yes ]; then
        [ -z "$DIR" ] || die "give a backup directory or --accept-loss, not both"
    else
        [ -n "$DIR" ] || die "give the directory of your backup, or --accept-loss"
        check_backup "$DIR"
    fi
    check_chip
    if [ -n "$DIR" ]; then regout0=$(saved_regout0 "$DIR/uicr-1.bin") || exit 1
    else regout0=$(word "$WORK/chip.log" 0x10001304); fi
    [ ${#regout0} -eq 8 ] || die "the I/O voltage setting cannot be read"
    set -- -c "nrf5 mass_erase"
    # The erase resets the chip's own I/O voltage to 1.8 V.
    [ "$(lower "$regout0")" = ffffffff ] || set -- "$@" -c "flash fillw 0x10001304 0x$regout0 1"
    echo "Erasing and programming ..."
    ERASED=yes
    swd "$WORK/install.log" "$@" -c "flash write_image image.hex" -c "verify_image image.hex" || die "OpenOCD failed"
    verified "$WORK/install.log"
    echo
    echo "INSTALLED: $FILE"
}

update() {
    [ "$ACCEPT_LOSS" = no ] && [ -z "$DIR" ] || die "update takes only FILE.hex"
    make_work
    check_hex "$FILE" "$HASH"
    check_chip
    echo "Programming ..."
    ERASED=yes
    swd "$WORK/update.log" -c "flash write_image erase image.hex" -c "verify_image image.hex" || die "OpenOCD failed"
    verified "$WORK/update.log"
    echo
    echo "UPDATED: $FILE"
}

restore() {
    [ -z "$HASH" ] && [ "$ACCEPT_LOSS" = no ] || die "restore takes only BACKUP_DIR"
    check_backup "$DIR"
    make_work
    cp -- "$DIR/flash-1.bin" "$WORK/flash.bin" && cp -- "$DIR/uicr-1.bin" "$WORK/uicr.bin" &&
        cmp "$DIR/flash-2.bin" "$WORK/flash.bin" && cmp "$DIR/uicr-2.bin" "$WORK/uicr.bin" || die "cannot copy the backup"
    check_chip
    echo "Erasing and writing the backup back ..."
    ERASED=yes
    swd "$WORK/restore.log" -c "nrf5 mass_erase" \
        -c "flash write_image flash.bin 0x00000000 bin" -c "flash write_image uicr.bin 0x10001000 bin" \
        -c "verify_image flash.bin 0x00000000 bin" -c "verify_image uicr.bin 0x10001000 bin" || die "OpenOCD failed"
    verified "$WORK/restore.log"
    echo
    echo "RESTORED: $DIR"
}

unlock_and_install() {
    [ "$ACCEPT_LOSS" = yes ] && [ -z "$DIR" ] ||
        die "a protected chip cannot be backed up: unlocking it destroys the firmware on it. If you accept that, add --accept-loss"
    make_work
    check_hex "$FILE" "$HASH"
    if [ -n "${INTERFACE:-}" ]; then set -- -f "$INTERFACE"
    else set -- -f interface/stlink-dap.cfg -c "transport select dapdirect_swd"; fi
    echo "Looking at the protection ..."
    # The status says little here: OpenOCD cannot examine a locked chip.
    run_openocd "$WORK/lock.log" "$@" -f target/nrf52.cfg -c "init" -c "exit"
    grep -q "AP lock engaged" "$WORK/lock.log" ||
        die "OpenOCD does not report the protection. If the chip can be read, make a backup and use install"
    echo "Unlocking (this erases the chip) and programming ..."
    ERASED=yes
    run_openocd "$WORK/unlock.log" "$@" -f target/nrf52.cfg -c "init" -c "nrf52_recover" -c "reset halt" \
        -c "$READ_IDENTITY_1" -c "$READ_IDENTITY_2" \
        -c "flash write_image image.hex" -c "verify_image image.hex" -c "reset run" -c "exit" || die "OpenOCD failed"
    verified "$WORK/unlock.log"
    [ "$(word "$WORK/unlock.log" 0x10000100)" = 00052840 ] || die "this is not an nRF52840"
    echo
    echo "INSTALLED: $FILE"
    [ "$(word "$WORK/unlock.log" 0x40000640)" != 00000001 ] ||
        echo "NOTE: the chip makes its own I/O voltage, now 1.8 V. If the UART stays silent, report this line."
}

[ $# -gt 0 ] || { usage; exit 2; }
COMMAND=$1
shift
FILE=''
DIR=''
HASH=''
ACCEPT_LOSS=no
case $COMMAND in
backup) [ $# -eq 0 ] || die "backup takes no arguments" ;;
install | update | unlock-and-install)
    case ${1:-} in '' | -*) die "no .hex file given" ;; esac
    FILE=$1
    shift
    ;;
restore) ;;
-h | --help | help) usage; exit 0 ;;
*) usage >&2; die "unknown command: $COMMAND" ;;
esac
while [ $# -gt 0 ]; do
    case $1 in
    --accept-loss) ACCEPT_LOSS=yes ;;
    --sha256)
        [ $# -ge 2 ] || die "--sha256 needs a hash"
        HASH=$2
        is_hash "$HASH" || die "not a SHA-256: $HASH"
        shift
        ;;
    -*) die "unknown option: $1" ;;
    '') die "an empty argument" ;;
    *) [ -z "$DIR" ] || die "too many arguments: $1"; DIR=$1 ;;
    esac
    shift
done
command -v "$OPENOCD" >/dev/null 2>&1 || die "OpenOCD is not installed ($OPENOCD)"
case $COMMAND in
backup) backup ;;
install) install ;;
update) update ;;
restore) restore ;;
unlock-and-install) unlock_and_install ;;
esac
