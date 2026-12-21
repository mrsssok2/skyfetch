#!/usr/bin/env bash
# One-line host summary of a scripts/host_monitor.sh file (used in every run's summary.txt).
f=$1
[ -s "$f" ] || { echo "host: no host.tsv"; exit 0; }
awk -F'\t' 'BEGIN{l=0;c=0;w=0;s=0;g=0;gm=0;gap=0} NR>1{
  if($3+0>l)l=$3+0; if($4+0>c)c=$4+0; if($5+0>w)w=$5+0; if(m==""||$6+0<m)m=$6+0; if($7+0>s)s=$7+0;
  if($8!="NA" && $8+0>g)g=$8+0; if($9!="NA" && $9+0>gm)gm=$9+0; if($14!="NA" && $14+0>gap)gap=$14+0;
  lo[$12]=1; n=split($13,a,";"); for(i=1;i<=n;i++){ if(a[i]!="" && a[i]!="none"){ split(a[i],b,":"); ct[b[1]]=1 } } }
  END{ ol=""; for(k in lo) ol=ol (ol==""?"":",") k; oc=""; for(k in ct) oc=oc (oc==""?"":",") k;
    printf "host: load1_max=%.2f cpu_busy_max=%.1f iowait_max=%.1f mem_avail_min_mb=%d swap_used_max_mb=%d gpu_util_max=%d gpu_mem_max_mb=%d max_row_gap_s=%.1f lock_owners=%s containers=%s\n", l, c, w, m, s, g, gm, gap, ol, oc }' "$f" \
  | awk '{ for(i=1;i<=NF;i++){ if($i ~ /^lock_owners=|^containers=/){ split($i,kv,"="); n=split(kv[2],x,","); 
      for(a=1;a<=n;a++) for(b=a+1;b<=n;b++) if(x[a]>x[b]){t=x[a];x[a]=x[b];x[b]=t}; s=x[1]; for(a=2;a<=n;a++) s=s "," x[a]; $i=kv[1] "=" s } } print }'
