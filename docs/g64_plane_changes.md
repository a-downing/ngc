# G64 across machining-plane changes

**Keep the change.** Ten avoidable stationary boundaries disappeared in two CAM programs. The time savings are small. This cannot explain the historical [shortened pockets gap](program_benchmark.md#shortened-adaptive-pockets-results). That input stays in G17 and the offline search worked inside existing chains. A lower bound does not establish a feasible trajectory.

## Cause and scope

`Machine` resolves IJK, center and signed arc axis using the active plane. A plane selection alone emits no motion or synchronization request. The next command captures the plane in `activeModalGCodes()`. For eligible positive-feed G64 lines and arcs, `GeometryStreamProducer::processCommand` previously treated that difference as protected and called `flushContinuous()`, publishing a semantic chain end. The selected terminal route must reach rest.

`sameProtectedTrajectoryPresentation` now ignores only the three additional codes G17/G18/G19. The interpreter, activation records, tracker, timing and execution rules are unchanged. The same producer feeds Preview and timed planning. P, distance mode, offsets, tool, WCS, endpoint compatibility, exact motion, G53, rapid, spindle, probe, pause and synchronization checks remain in place.

The comparison change alone exposed a cluster fit failure. A G17 helix nearly reverses into two short lines, with G18 selected on the second line. Joining the lines put both between long anchors. The first quintic exceeded the programmed scale. The shared geometry builder now extends the existing bounded density retries to failed fits with two long anchors, regardless of plane. It leaves successful first fits alone, requires the ordered source-tube proof on every retry and still fails if four times the original full density is insufficient. This avoids a presentation dependency in spline construction.

## Matched Simulation

Linux Clang Release, rolling Spatial, velocity-targeted smoothing, programmed feed 100%, playback 10x. One serial run per input per version. Seconds below are baseline → final. Planned time sums selected, fully retired normal motion, including rapids and four 1 µs fixed spindle packets per run. No alternative was selected. Executed time is the Simulation program clock. The two triggered probes account for the residual 3.850848 s per run. Operator waits and planning are outside that clock. Each run auto-resumed one M0.

| Validation copy | G64 | Rapids | Planned | Executed | Saved (% executed) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1001 | 69.609992 → 69.127917 | 14.801811 | 84.411807 → 83.929732 | 88.262655 → 87.780580 | 0.482075 (0.5462%) |
| 1002_3d | 766.484117 → 766.402415 | 19.551055 | 786.035176 → 785.953475 | 789.886024 → 789.804323 | 0.081702 (0.0103%) |
| adaptive | 193.248530 | 14.494950 | 207.743483 | 211.594332 | 0 |
| adaptive_pockets | 160.359311 | 13.734140 | 174.093455 | 177.944303 | 0 |

Single values are unchanged. G64 savings were 0.693% and 0.0107% respectively. Rounding is independent. In table order, wall seconds including pauses were 9.227 → 9.119, 79.709 → 79.663, 21.527 → 21.547 and 18.213 → 18.216. Elapsed planning seconds were 0.047 → 0.049, 1.954 → 1.917, 0.350 → 0.347 and 0.339 → 0.345. Planning overlaps execution. These single trials do not establish throughput changes.

| Input | G64 chains | Activated windows | Moving successors | Terminal rests | Commands / block closures |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1001 | 8 → 1 | 20 → 14 | 0 → 1 | 20 → 13 | 256 / 270 |
| 1002_3d | 9 → 6 | 208 → 206 | 182 → 183 | 26 → 23 | 17647 / 17670 |
| adaptive | 1 | 26 | 13 | 13 | 1655 / 1669 |
| adaptive_pockets | 1 | 34 | 21 | 13 | 5178 / 5192 |

The eight baseline 1001 chains were N55, N60–65, N70–165, N170–350, N355–465, N470–485, N490–495 and N500–1260. All exited at zero. The merged chain still stops before N1265 M5. Its moving window transition was 0.762075 in/s.

At each validated marker hit the private NRT trace evaluated the selected polynomial at its exact marker parameter. These speeds describe activation stations on prepared curves. A blend can trim away the original vertex. All ten baseline entries below were zero.

| Input | Incoming blocks in order | Final speed (in/s) |
| --- | --- | --- |
| 1001 | N60, N70, N170, N355, N470, N490, N500 | 0.956589, 0.205330, 0.465161, 0.204175, 0.465162, 0.954400, 0.205313 |
| 1002_3d | N26860, N42070, N56945 | 0.266537, 0.266359, 0.267607 |

The standalone G17 blocks N26880, N42095 and N56965 in 1002_3d precede rapids N26885, N42100 and N56970. All three rapids still activated in G17 at zero. The slowest selected moving successor in 1002_3d was 0.027265 in/s in both runs. No supply rests, restarts or fault tails occurred. No additional zero speeds appeared at internal G64 markers or execution span ends (threshold 1e-8 in/s). This check does not search for roots inside every polynomial.

## Validation and evidence

The final selected marker and chunk traces matched the comparison-only build exactly on all four inputs. Both controls also matched baseline exactly. The worker oracle checked source ownership, selected activation order, completion watermarks and nested returns. All runs completed with identical command text, marker modal codes, closure order, final tool and pose per pair. Final XYZ in table order were (1.1129, 9.0345, 0), (2.3116, 9.1742, 0), (1.2522, 9.1614, 0) and (0.599, 4.2152, 0) within 1e-8 inch. ABC were zero, tools 13/7/2/2, spindle off, modes G0 G17 G90 G91.1 G94 G20 G49 G54 G64. All had Completed fences, zero velocity, acceleration, queue and live tickets, and equal entered and retired counts.

Local evidence uses `b=build/release-plane-yBrlra` and `d=build/validation-plane-RRosyN`. NGC started at 97a93c9, PathTempo at 4bc4b55. Use fresh directories for reproduction. The validation manifest covers private CAM copies with the standard Z−5 adjustment except pockets, G49 before final retract, autoload, machine and tool inputs. Each child ran in its own directory with the external executor disabled.

```bash
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$b" -j8
python3 tools/atomic_planning_validation.py --root "$d" prepare >"$d/hashes"
diff docs/atomic_planning_validation.sha256 "$d/hashes"
python3 tools/atomic_planning_oracle.py --root "$d"
python3 "$d/trace.py"
cmake -S "$d/source" -B "$d/oracle" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/oracle" -j8 --target ngc_simulation_diagnostic
cp "$d/oracle/ngc_simulation_diagnostic" "$d/$arm"
bash "$d/run.sh" "$arm" 1001 1002_3d adaptive adaptive_pockets
```

Use the saved private scripts. Run the last three commands with `arm=base` before edits, `new` after copying the changed PreparedGeometry.h into the oracle tree, then `final` after copying PreparedGeometry.cpp too. See `$d/{base,new,final}-*/{trace,errors}`, `analysis-final.log` and `verify.log` from `analyze-final.py` and `verify.py`. The stock diagnostic was saved at `$b/baseline-diagnostic`. Measurements use the instrumented worker throughout.

```bash
cmake --build "$b" -j8
bash tools/atomic_planning_bench81/decision.sh "$b"
ctest --test-dir "$b" -E '^ngc_(mesa_backend|huanyang_spindle)_configuration$' --output-on-failure --output-log "$b/release.log"
git diff --check
```

Decision 15 and 20/20 permitted tests passed. Both excluded checks launch physical executables, including the Huanyang diagnostic in configuration-only mode. IPC used the ordinary test peer. No hardware or RT tests ran.

`continuousPlaneChanges` in PlanningWindowPoolTests.cpp covers standalone and inline selection, tangent line/arc and arc/arc motion, a non-tangent helix, the cluster, selected presentation, protected P and G91 changes and final drain. The original code failed the chain count (`$b/red.log`). An earlier F60 baseline also hit a non-monotone Ruckig law on the isolated G18 quarter-circle (`red-f60.log`). That isolated timing issue remains outside this fix. At F30 the original split path finished. The comparison-only change failed geometry preparation (`green.log`, detail in `run60.log`). An initial 20,000-tick test limit was too short at F30 for both original and refined paths. With 100,000 ticks the isolated F30 baseline and both refined feeds passed (`trial.log`, `trial2.log`). No CAM feed changed.
