# Prospective stationary startup A/B diagnostic

Base: PR15, commit 2a39559fc0cdc034de2411fb5e634fbcfb94bd52. This is a diagnostic-only, no-motion experiment in four independent, bounded GitHub-hosted containers; no production configuration changes or action goals.

- A: 0 s observer startup deferral for planner_server, controller_server and bt_navigator; two runs.
- B: 8 s deferral for those same read-only GetState clients; two runs.
- Both: identical checked-out code and workflow, identical readiness, positive prior, stationary/freshness and cleanup gates; map_server and amcl unchanged. Unique partitions, separate runners, same OS/container tag and package install list; report actual package versions and acknowledge runner/package variation.
- Primary outcome: count of complete valid 10/10 readiness plus existing prior/freshness/cleanup success per condition. Separately report each gate vector, first request timestamps, lifecycle states, failures before cleanup, stationary drift/samples and requested update outcomes. Record missing or infrastructure-failed outcomes separately, never as successes.
- Four attempts fixed before CI. No failed-job substitution, retries, threshold changes, selective reporting or movement. Keep all matrix job outcomes, including failure.
- This small diagnostic comparison can support or weaken the contention hypothesis, not establish causality, statistical superiority, general navigation readiness or hardware validation. No merge follows from this experiment alone.
