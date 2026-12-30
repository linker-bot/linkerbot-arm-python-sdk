# Coordinated dependency checks

Daily CI resolves the default branch of each companion SDK at the start of
the run. The resolved commits feed the test, package and integration
jobs, including the native sources used to build Transport. Linux and Windows
therefore use the same revisions even when a dependency moves during the run.
Scheduled and manual jobs also resolve the ROS wrapper before its matrix starts.

For a same-repository pull request in the official organization from a
`release/*` branch, CI first looks for the exact same branch in each official
dependency. Missing branches use the default branch. Failed remote lookups
stop the run. Fork pull requests always use the default branches.

For a manual run, set a repository input such as `transport_ref` or
`hand_cpp_ref` to a branch, tag or full commit SHA. These inputs take priority
over the shared `dependency_ref`. Leave both blank to use the repository's
default branch. A shared ref must exist in every selected dependency that
has no override. Use the individual inputs when testing unrelated commits.

Only daily CI resolves moving sources. Package constraints and release
validation are separate. The Transport release workflow uses the reviewed
C++ revisions in its native build action.
