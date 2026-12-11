#!/bin/bash
# Design memo (public repo, 2026-12)
# Role: writes the Fast DDS profiles of the two-PC link from the three templates next to it (gateway, network tools, main PC).
# In/out: control-PC wired address, main-PC address, a new output folder -> fastdds_c6_gateway.xml, fastdds_c6_net_tools.xml, fastdds_main_pc.xml.
# Why: run_real_step3.sh step 5 makes fresh profiles in each result folder, so the addresses live only in its arguments.
# Fill the T2 profile templates (2026-11-19).  make_t2_profiles.sh <ctrl_ip> <main_ip> <out_dir>
#   router (T2, decided 2026-11-19): make_t2_profiles.sh <CTRL_PC> <MAIN_IP> <out>
#   (direct link only if T2 fails the criteria: make_t2_profiles.sh <CTRL_DIRECT_IP> <MAIN_DIRECT_IP> <out>)
# Writes <out>/fastdds_c6_gateway.xml and fastdds_c6_net_tools.xml (control PC), fastdds_main_pc.xml (copy to main PC).
set -eu
CTRL=$1; MAIN=$2; OUT=$3; T=$(dirname "$0")
[ -e "$OUT" ] && { echo "exists: $OUT"; exit 2; }
mkdir -p "$OUT"
sed -e "s/WIRED_IP/$CTRL/g" -e "s/MAIN_IP/$MAIN/g" $T/fastdds_c6_gateway_t2.xml.template > $OUT/fastdds_c6_gateway.xml
sed -e "s/WIRED_IP/$CTRL/g" -e "s/MAIN_IP/$MAIN/g" $T/fastdds_c6_net_tools_t2.xml.template > $OUT/fastdds_c6_net_tools.xml
sed -e "s/MAIN_IP/$MAIN/g" -e "s/CTRL_IP/$CTRL/g" $T/fastdds_main_pc_t2.xml.template > $OUT/fastdds_main_pc.xml
grep -c "$CTRL\|$MAIN" $OUT/*.xml
