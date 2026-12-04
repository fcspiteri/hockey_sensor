# Workspace Engineering & Execution Rules

## Long-Running Task Monitoring & Stall Recovery
- For any command, build, simulation, or script that may run longer than 10 seconds, always set `NotificationTimeoutSeconds=60` and pair asynchronous monitoring with `schedule(DurationSeconds=60, TimerCondition='any')`.
- Periodically inspect running background tasks (`manage_task(Action='status')` or task logs) when notified so hung processes never sit unnoticed.
- **If a stall occurs**: diagnose the blocker from logs/output, resume from the latest saved state/checkpoint where possible, and keep progress moving.
- **If a task stalls repeatedly at the same point (2+ times)**: do not retry the identical run—pivot to a different approach (e.g., checkpoint already-clean work, shrink the failing subproblem, add hard termination bounds, or change algorithms).
