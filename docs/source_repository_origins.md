# Imported package origins

The workspace was consolidated from four independent Git working trees so a
Raspberry Pi can obtain all packages with one clone. Their original upstreams
and imported base commits were:

| Workspace path | Original remote | Imported base |
|---|---|---|
| `src/FanciSwarm_urdf` | `https://github.com/fancinnov/FanciSwarm_urdf.git` | `69e4f64` |
| `src/fcu_core_v2` | `https://github.com/fancinnov/fcu_core_v2.git` | `d0be7a2` |
| `src/fcu_core_rviz_swarm_goals_plugin` | `https://github.com/fancinnov/fcu_core_rviz_swarm_goals_plugin.git` | `038ccb8` |
| `src/quadrotor_msgs` | `https://github.com/fancinnov/quadrotor_msgs.git` | `5abc701` |

Only `src/fcu_core_v2` had uncommitted source changes at consolidation time;
those changes are included in the workspace-level migration commit. The other
three package working trees matched their listed upstream commits.
