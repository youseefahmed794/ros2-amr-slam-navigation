# Stationary read-only evidence (CI only)

This PR extracts only the read-only observer, clock/sample/lifecycle evidence,
and related tests from draft PR #22, exact commit
`1c54f98a1195bdaca83571dba705252301794678`.
The production module `amr_slam_navigation/runtime_observer.py` and all other
production source, launch files and configurations are unchanged relative to main.
Cancellation, terminal result, action-client and movement logic remain exclusively
in the draft; they are not part of this extraction.

The original exact-source experiment [53028010604](https://github.com/youseefahmed794/ros2-amr-slam-navigation/actions/runs/53028010604)
passed both independently staged headless Jazzy/Gazebo stationary trials:
11 current active lifecycle responses, five fresh source/receipt streams, action
server attribution from graph discovery only, no action client or goal, no
command bridge subscriber, and no nonzero velocity observed. Independent
stationary ground-truth reports recorded 766 and 719 samples with maximum drift
approximately 1.62e-12 m. All owned process groups stopped; the ordinary moving
gate remained false as intended. Regular CI was 202 passed, 10 skipped and
39 colcon test entries without errors/failures; the older baseline also passed
both trials. These are **historical results of PR #22**, not results for this
extracted branch.

The new workflow independently repeats two fixed trials on its exact checkout.
It stages only disposable files with the bridge stripped to GZ_TO_ROS; checks
localhost and unique partition, disabled planning and read-only bridge; starts the
existing stationary worker and independent extracted observer in separate bounded
process groups. The stationary worker alone publishes a positive AMCL prior and
requests the two existing bounded no-motion localization updates; the read-only
observer creates subscriptions and reads lifecycle state only. The separate
passive snapshot requires all original non-actuation prerequisites and current
evidence predicates, and an absent command bridge subscriber. The moving gate
must remain false. The combined runner requires both workers and owned cleanup
to pass. Native message fixtures retain the exact NumPy AMCL predicate boundary
and malformed-input rejection. No movement or action goals are part of this test.

Do not label this extraction a runtime motion verification, hardware validation,
continuous localization proof or successful cancellation. Preserve all trial
results, including failures. No production change or deployment is authorized by
this diagnostic.
