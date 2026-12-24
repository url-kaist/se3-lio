---
venue: ICRA
year: 2026
repo: url-kaist__se3-lio
url: https://github.com/url-kaist/se3-lio
commit: e993b21
paper: "SE(3)-LIO: Smooth IMU Propagation With Jointly Distributed Poses on SE(3) Manifold for Accurate and Robust LiDAR-Inertial Odometry"
languages: C++, Python
ros: none (offline Python command line; the ROS 1 Noetic and ROS 2 Humble nodes were not run)
upstream_docker: "docker/python works (installs v0.2.0); docker/ros1 and docker/ros2 not tried"
replication_files: docker/Dockerfile.demo, docker/demo/ (fetch_data.py, run_demo.py, pipeline_v010.py, evaluate_ate.py, ntu_v0.1.0.yaml, requirements.txt)
base_image: ubuntu:22.04
gpu_required: "no"
data: "downloaded NTU VIRAL sbs_01 and spms_01, complete (9.6 GB of zips; 9.5 GB kept: all LiDAR and IMU messages) and their Leica ground truth; on a second computer also eee_01 and nya_01"
demo: "se3_lio_pipeline, v0.1.0 and main, offline on complete NTU VIRAL sequences; ATE RMSE against Table I, with and without the IMU-to-prism lever arm; optional: the LiDAR-IMU extrinsic of the dataset authors"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/url-kaist__se3-lio:demo . && python3 docker/demo/fetch_data.py <data> && docker run --rm --network none -v <data>:/data:ro osrr/url-kaist__se3-lio:demo"
result: partial
result_detail: "v0.1.0, unchanged parameters, ATE RMSE as in the paper (IMU against prism): eee_01 0.210 m (Table I 0.246), nya_01 0.214 (0.253), sbs_01 0.227 (0.268), spms_01 0.276 (0.321); all scans processed, criterion +-25 % met, but always about 15 % lower. With the LiDAR-IMU extrinsic of the dataset authors instead of the one in ntu.yaml: 0.242, 0.244, 0.258, 0.335, within 5 % of Table I. This metric hides the differences between methods, because the 0.4 m lever arm to the prism dominates it. 4 of 13 sequences; no baselines or ablation"
fixes: "streaming bag reader for v0.1.0, which exceeds 6 GB on spms_01 (same trajectory byte for byte on sbs_01); fetch script that keeps only the LiDAR and IMU topics; own evaluation script"
image_size: 1.41 GB
build_minutes: 23
work_minutes: 95
date: "2026-12-24"
---

## Summary

SE(3)-LIO is a LiDAR-inertial odometry method. It propagates the IMU on the SE(3) manifold and gives each deskewed point a covariance. The repository has a C++ core, Python bindings with an offline command line, and ROS 1 and ROS 2 nodes.

The offline command line ran on four complete sequences of NTU VIRAL, one of the paper's three datasets (two of them were added on a second computer, see the reviewer note). No scan was lost. With the released parameters the ATE is 0.210, 0.214, 0.227 and 0.276 m on `eee_01`, `nya_01`, `sbs_01` and `spms_01`; Table I gives 0.246, 0.253, 0.268 and 0.321 m. All four are inside the ±25 % fixed before the runs, and all four are about 15 % lower than the paper.

The LiDAR-IMU extrinsic very probably explains this difference. The one in `ntu.yaml` is not that of the dataset. With the extrinsic used by the dataset authors, the ATE is 0.242, 0.244, 0.258 and 0.335 m, within 5 % of Table I on all four sequences.

This agreement says little about the differences between methods. The ground truth is the position of a prism 0.4 m from the IMU, and the values of Table I match a comparison that ignores this distance. The lever arm alone costs 0.24 to 0.28 m, so a perfect trajectory would score about the same. With the lever arm compensated, SE(3)-LIO has 0.07 to 0.11 m on the three calmer sequences and 0.23 to 0.30 m on `spms_01`; the FAST-LIO2 trajectories published by the dataset authors have 0.05 to 0.09 m and 0.21 m. On these four sequences we could therefore not confirm that SE(3)-LIO is more accurate than FAST-LIO2. The settings behind those published trajectories are not known, and we did not run FAST-LIO2 ourselves.

The result is `partial`: 4 of the 13 sequences, no baselines run, no ablation, and a metric that hardly separates the methods.

## Repository

- `cpp/se3_lio/`: core without ROS (propagation and deskewing in `core/state_predict.cpp`, iterated update in `core/state_update.cpp`, voxel map from HKU-MARS VoxelMap).
- `python/`: package `se3-lio` with the command line `se3_lio_pipeline`; `python/benchmark/`: parameter sweeps and `evaluate.py`.
- `config/`: one parameter file per dataset. `ros/`: nodes. `docker/`: the authors' images.

**Version.** The repository does not name the version of the paper.

| Version | Date | Notes |
| --- | --- | --- |
| no release | 21 April to 17 June 2026 | oldest public `ntu.yaml` (first named `params.yaml`): 0.5 m downsampling, 4 iterations |
| v0.1.0 (PyPI 0.1.0) | 18 June 2026 | first release; used as the paper's version; 0.25 m, 3 iterations (changed on 17 June, 524e009) |
| v0.2.0 (PyPI 0.2.0) | 4 July 2026 | parameters retuned by sweeps on the test datasets ("sweep-best params", 38715d3); sliding map |
| main e993b21 | 5 September 2026 | gravity on S² (17 error states instead of 18), streaming reader |

v0.1.0 was chosen because it is the first release and precedes the "sweep-best" retuning. Its `ntu.yaml` had already been changed one day before the release; the reviewer note gives the results with the older values. It is not proven to be the code behind the tables: the state in Eq. (5) of the paper has no gravity term, while the code of every version estimates gravity.

## Steps

1. **Data.** NTU VIRAL is public without an account on Hugging Face (copy by the dataset authors). Newer College is behind a request form, and no download was found for the authors' own dataset (CW, CCW, mid). Each NTU VIRAL sequence is a deflated zip of 2.0 to 8.7 GB, so topics cannot be picked by HTTP ranges: the zip is downloaded, its SHA-256 checked, and the LiDAR and IMU messages copied to a smaller bag. The number of copied messages equals the index of the original bag.
2. **Choice of sequences.** The paper writes `sbs` and `spms` without saying which of the runs 01 to 03. The authors' registry (`python/benchmark/datasets/ntu.yaml`) lists the `_01` runs. The six `_01` zips are 32.5 GB; `sbs_01` and `spms_01` (9.6 GB) fit the 10 GB limit, and `spms` is the aggressive sequence that the paper highlights.
3. **Criterion**, written at 04:17 before any run: with v0.1.0 and its own `ntu.yaml`, at most 5 scans without a pose, and ATE RMSE (evo, rigid alignment, whole sequence, no lever-arm compensation) within ±25 % of Table I for both sequences.
4. **Metric check.** The paper does not mention the lever arm, and the authors' `evaluate.py` does not compensate it. The evaluator was run on the 18 FAST-LIO2 trajectories published by the dataset authors (`ntu-aris/fastlio2_sample`). Without compensation they give 0.267 m on `sbs_01` and 0.244 m on `eee_01`; the paper gives 0.27 and 0.250 for FAST-LIO2. With compensation they give 0.086 and 0.069 m. Table I is thus very probably uncompensated (our reading; the paper does not say it).
5. **Upstream image.** `docker/python/Dockerfile` builds and installs v0.2.0 from PyPI. It ran `sbs_01` completely.
6. **Demo image.** v0.1.0 from PyPI and `main` compiled from this checkout, in two virtual environments. The 5 unit tests pass.
7. **First run.** `sbs_01` worked with both versions. The demo still printed FAIL, because `pytest` could not enter `/home/demo` under another user ID; the working directory was changed, and the rerun printed PASS with the same trajectories.
8. **Memory.** v0.1.0 was killed on `spms_01` at the 6 GB container limit: it converts all scans before it starts. `docker/demo/pipeline_v010.py` replaces that list by a streaming reader and leaves the installed package unchanged. On `sbs_01` its trajectory is byte-identical to the one of the original command line.

## Result

ATE RMSE in metres. "As in the paper" compares the IMU with the prism, using evo with its default 0.01 s pairing. The other columns interpolate the ground truth at the scan times, which uses more scans.

| Sequence | Trajectory | Table I | As in the paper | Interpolated | Lever arm compensated |
| --- | --- | --- | --- | --- | --- |
| sbs_01 | **SE(3)-LIO v0.1.0** | 0.268 | **0.227** | 0.232 | 0.109 |
| sbs_01 | SE(3)-LIO v0.2.0 (upstream image) | 0.268 | 0.228 | 0.233 | 0.109 |
| sbs_01 | SE(3)-LIO main | 0.268 | 0.227 | 0.232 | 0.109 |
| sbs_01 | FAST-LIO2, dataset authors' sample | 0.27 | 0.265 | 0.267 | 0.086 |
| spms_01 | **SE(3)-LIO v0.1.0** | 0.321 | **0.276** | 0.300 | 0.242 |
| spms_01 | SE(3)-LIO main | 0.321 | 0.272 | 0.295 | 0.226 |
| spms_01 | FAST-LIO2, dataset authors' sample | 3.12 | 0.305 | 0.314 | 0.210 |

```
[demo] sequence version  scans poses  pairs  Table I  evo    interp  prism-compensated  lever arm alone
[demo] spms_01  v0.1.0    4183  4182   3258  0.321    0.276  0.300   0.242              0.241
[demo] spms_01  main      4183  4182   3258  0.321    0.272  0.295   0.226              0.241
[demo] RESULT: PASS (v0.1.0: every scan has a pose, ATE within 25% of Table I, unit tests)
[demo] sbs_01   v0.1.0    3542  3541   2835  0.268    0.227  0.232   0.109              0.278
[demo] sbs_01   main      3542  3541   2835  0.268    0.227  0.232   0.109              0.278
[demo] RESULT: PASS (v0.1.0: every scan has a pose, ATE within 25% of Table I, unit tests)
```

- Review: a separate script on the saved trajectories gives the same interpolated and compensated values (0.232 / 0.109 and 0.299 / 0.242 m for v0.1.0; 0.267 / 0.086 and 0.314 / 0.210 m for the FAST-LIO2 samples).
- `sbs_01` was run twice with v0.1.0 and main: the trajectories are byte-identical. `spms_01` was run once per version.
- One scan per sequence has no pose: the synchroniser found no IMU cover for it.
- The two sequences ran in separate containers, not in one as in the command below. Wall times, on a shared machine with load 10 to 24 and 2 CPUs, were 517 to 831 s for v0.1.0 and 321 to 554 s for main. They are not comparable with the paper's timing.

**Findings for a reader of the paper**

- FAST-LIO2 on `spms`: the paper reports 3.12 m, and its Fig. 7 shows the drift. The trajectories published by the dataset authors give 0.314, 0.331 and 0.227 m on `spms_01` to `03`, without compensation. The paper used the default parameters of each baseline; how the samples were made is not known here, so the two are not in contradiction.
- Tables I and II (arXiv v1, the only version). The full method has the same six values in both to within 0.001 m, but under different sequence names: the row of Table II (0.321, 0.246, 0.269, 0.253, 0.204, 0.238) follows the order `spms, eee, sbs, nya, rtp, tnp` of Table I. An earlier version of this log said that the column headers of Table II seem to be in the wrong order. That was too strong: the SO(3) × R³ row fits the headers as printed (it is close to PV-LIO in Table I), so perhaps only the two SE(3) rows are in another order.
- Time stamps: shifting the estimates by about -0.11 s lowers the compensated ATE to 0.072 m (`sbs_01`) and 0.132 m (`spms_01`) for v0.1.0, and to 0.029 and 0.060 m for the FAST-LIO2 samples. The same shift fits both methods on all sequences tried. An earlier version of this log named an offset between the LiDAR and Leica clocks as a possible cause; the source is not proven (see the reviewer note). This is a diagnostic; no result above uses it.

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/url-kaist__se3-lio.git
cd url-kaist__se3-lio
docker build -f docker/Dockerfile.demo -t osrr/url-kaist__se3-lio:demo .
python3 docker/demo/fetch_data.py <data>          # 9.6 GB of downloads, resumable
docker run --rm --network none -v <data>:/data:ro osrr/url-kaist__se3-lio:demo
```

The demo prints one table and `RESULT: PASS` or `FAIL`. To use the LiDAR-IMU extrinsic of the dataset authors, add `-e EXTRINSIC=dataset` (this option was added after the results were known; the default demo is unchanged). To keep the trajectories, add `--user "$(id -u):$(id -g)" -e OUT_DIR=/out -v <out>:/out`. Existing trajectories in `<out>` are evaluated again and not recomputed. `spms_01` needs up to 6 GB of memory, file cache included. The voxel map uses 8 threads. With fewer cores, add `-e OMP_THREAD_LIMIT=<cores> -e OMP_WAIT_POLICY=passive`: limited to 2 cores, `sbs_01` with v0.1.0 took 285 s with these two settings and had not finished after 10 minutes without them. Other sequences: `fetch_data.py <data> eee_01 rtp_01 tnp_01` (`nya_01` is a zip inside a zip, which the script does not handle).

## Limitations / notes

- Not run: the NTU VIRAL sequences `rtp` and `tnp` of Table I, Newer College (request form), the authors' own dataset (no download found), the baselines, and the ROS nodes.
- The ablation of Table II cannot be repeated from the repository: no switch for the SO(3) × R³ baseline or for removing UAMC was found in the code.
- The authors' benchmark registry limits the sequences to 800 or 1200 scans. The runs here use all scans, and Table I was not made with these limits (see the reviewer note).
- Hugging Face and the Ubuntu mirrors were slow; most of the 23 build minutes are downloads.

## Reviewer note (2026-12-24)

Checked on a second computer (2 CPUs, no GPU) with the same image, built again there. Raw outputs are kept; the ATE was also computed with a second script that shares no code with `evaluate_ate.py`, and both agree to 0.001 m.

**Two more sequences, one repeated.** The criterion for `eee_01` and `nya_01` was written before their first run and is the one of the steps above. Both bags are complete (3987 and 3950 scans, no gap in the LiDAR stamps). They came from an earlier conversion to ROS 2 and were converted back to ROS 1; all stamps, points and IMU values are equal in both formats. `sbs_01` was fetched with `fetch_data.py` and gave the values of the table above again. `spms_01` gave 0.279 m (v0.1.0) and 0.271 m (main) instead of 0.276 and 0.272 m, the same with one and with two threads, so the small difference probably comes from the computer.

**The LiDAR-IMU extrinsic very probably explains the 15 %.** `config/ntu.yaml` has `t_exts: [-0.011, -0.02329, 0.04412]` in every public version. These are the values of the Livox Mid-360 and its internal IMU in FAST-LIO (`mid360.yaml`). For the Ouster and the VectorNav IMU of NTU VIRAL, the dataset authors use `[-0.05, 0, 0.055]` without rotation (`config/ntuviral.yaml` in brytsknguyen/FAST_LIO and SLICT). The code uses the same convention as FAST-LIO (LiDAR point to IMU frame). The difference moves the reported position by about 4 cm towards the prism, so the uncompensated ATE becomes smaller, not larger. Before any run with the other extrinsic we wrote down what would support this explanation: at most 5 % from Table I on at least three of four sequences. It is met on all four.

ATE RMSE in metres, 0.01 s pairing, in brackets the value with the lever arm compensated:

| Parameters | Extrinsic | eee_01 | nya_01 | sbs_01 | spms_01 |
| --- | --- | --- | --- | --- | --- |
| Table I of the paper | | 0.246 | 0.253 | 0.268 | 0.321 |
| v0.1.0 (0.25 m, 3 iterations) | as released | 0.210 (0.096) | 0.214 (0.091) | 0.227 (0.109) | 0.279 (0.246) |
| v0.1.0 | dataset authors | 0.242 (0.078) | 0.244 (0.069) | 0.258 (0.091) | 0.335 (0.295) |
| April 2026 (0.5 m, 4 iterations), v0.1.0 code | as released | 0.210 (0.094) | 0.214 (0.088) | 0.228 (0.108) | 0.287 (0.254) |
| April 2026, v0.1.0 code | dataset authors | 0.243 (0.077) | 0.246 (0.069) | 0.259 (0.091) | 0.329 (0.286) |
| main e993b21 | as released | 0.209 (0.094) | 0.213 (0.087) | 0.227 (0.109) | 0.271 (0.226) |
| main e993b21 | dataset authors | 0.241 (0.077) | 0.246 (0.068) | 0.259 (0.093) | 0.292 (0.224) |

- On `eee_01`, `nya_01` and `sbs_01` the error with the lever arm compensated also falls, by 15 to 25 %. On `spms_01` it does not: it rises with the two older parameter sets and is unchanged with main. `spms_01` reacts strongly to small changes: with the April parameters, the new translation alone gives 0.315 m (0.263), and removing only the rotation of 1.1° gives 1.053 m (1.262). Its agreement with Table I is therefore weaker evidence. On `sbs_01` the translation alone has the full effect (0.260 m), the rotation almost none (0.229 m).
- This is indirect evidence. We do not know which file the authors used for the paper.
- `config/ncd.yaml` has the same translation. It was not tested.

**Other checks**

- *Registry limits.* Table I was not made with the 800 or 1200 scans of the benchmark registry. The first 800 scans give 0.03 to 0.07 m on `eee_01`, `nya_01` and `sbs_01`, the first 1200 scans 0.08 to 0.13 m (`spms_01`: 0.20 and 0.24 m), for SE(3)-LIO and similarly for FAST-LIO2. (On `sbs_01`, a run with `--max-frames 800` gave the first 800 poses of the complete run, byte for byte.)
- *Pairing.* `evaluate.py` of the repository pairs within 0.02 s instead of the 0.01 s of evo. This adds at most 0.03 m.
- *Memory.* The streaming reader is in main since 11 July 2026 (f712776). PyPI still has 0.2.0 of 4 July, which reads the whole bag first.
- *Time shift.* Without any odometry, the acceleration of the IMU and that of the prism fit best with an offset of 0.00 to +0.05 s between the IMU and the Leica stamps (the peak is broad). So the shift of -0.11 s is probably not between these two clocks. The LiDAR stamps are a possible source; this is not proven.
- *Default demo.* After these results, `EXTRINSIC=dataset` was added to `run_demo.py`. The default run and its criterion did not change. The image was built from a fresh clone of the branch, and the default demo gave:

```
[demo] sequence version  scans poses  pairs  Table I  evo    interp  prism-compensated  lever arm alone
[demo] sbs_01   v0.1.0    3542  3541   2835  0.268    0.227  0.232   0.109              0.278
[demo] sbs_01   main      3542  3541   2835  0.268    0.227  0.232   0.109              0.278
[demo] spms_01  v0.1.0    4183  4182   3258  0.321    0.279  0.302   0.246              0.241
[demo] spms_01  main      4183  4182   3258  0.321    0.271  0.295   0.226              0.241
[demo] RESULT: PASS (v0.1.0: every scan has a pose, ATE within 25% of Table I, unit tests)
```
