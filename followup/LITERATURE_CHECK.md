# Literature claims used in the follow-up, and how each was verified (2026-11-27)

Only small pages and PDFs were fetched (arXiv abstract pages, single PDFs, Crossref metadata); no datasets.
The quotes below were re-checked against the fetched text with grep before they were used.
"Abstract" means only the abstract was read.

| source | read | verbatim quote(s) used |
|---|---|---|
| Lanegger, Oleynikova, Siegwart, Pantic, "When Your State Estimator Has Lost The Plot…", arXiv:2608.10623v1 (2026) | full text (PDF) | Abstract: "rely on idealized assumptions and tend to be overconfident". Sec. III: "converge to a solution with small residuals and seemingly consistent covariances, even though the resulting state estimate—particularly the pose—is incorrect". Fig. 3 (RoVIO): "While the ground truth remains largely within the 3σ bounds along the x-axis, this is not the case for the y- and z-axes at approximately 60 s and 120 s". Abstract: "51 %–58 % of labeled failures with 60 %–84 % precision". Detection delay is not reported. Covariance is compared only qualitatively. |
| Geneva, Eckenhoff, Lee, Yang, Huang, "OpenVINS: A Research Platform for Visual-Inertial Estimation", ICRA 2020 (udel.edu author PDF) | full text | "the estimator remains consistent" (simulation). Table I (20 sim runs): orientation/position NEES 2.203/1.880 (true calibration, online calibration on); 9.159/1045.174 (bad calibration, no online calibration). The paper does not mention χ² gating; that the gating exists comes from the repo config (`up_msckf_chi2_multipler`). |
| OpenVINS repo docs `docs/eval-error.dox` (commit 6948812) | local | Example `error_dataset` output on V1_01 (mono, posyaw): "NEES: mean_ori = 793.646 \| mean_pos = 13.095" (ov_slam) and "625.447 \| 10.629" (ov_vio). |
| Huang, Mourikis, Roumeliotis, IJRR 29(5) 2010, DOI 10.1177/0278364909353640 | abstract (Crossref) | "the covariance estimates of the EKF undergo reduction in directions of the state space where no information is available, which is a primary cause of the inconsistency" |
| Li & Mourikis, IJRR 32(6) 2013, DOI 10.1177/0278364913481251 | abstract (Crossref) | "both types of EKF approaches are inconsistent, due to the way in which Jacobians are computed" |
| Hesch, Kottas, Bowman, Roumeliotis, T-RO 30(1) 2014 | author PDF (partial text) | "spurious information along unobservable directions, which results in smaller uncertainties, larger estimation errors, and divergence" |
| Tuna, Nubert, Nava, Khattak, Hutter, X-ICP, arXiv:2211.16335 | abstract | "push optimization toward divergence along weakly constrained directions"; no numbers in the abstract |
| Liu et al., TLIO, arXiv:2007.01867v3 (local PDF) | full text | χ² gate "11.345 which corresponds to the 99th percentile of the χ2 distribution with 3 degrees of freedom"; "over 99% of the error points fall inside the 3σ"; "only 0.30% of the samples were beyond the 99 percentile critical value" |
| Jung, Boche, Barbas Laina, Leutenegger, arXiv:2409.12051 (ICRA 2025) | abstract | "uncertainty propagates not only into occupancy probabilities but also into alignment factors … that enter the probabilistic nonlinear least squares estimator". This is depth uncertainty, not state-covariance consistency. |
| Li & Waslander, arXiv:1909.08537 (SSRR 2019) | abstract | RAIM-inspired protection level; on EuRoC "significantly more reliable bound than the commonly used 3σ method" |
| Bhamidipati & Gao, arXiv:1910.02165 (ION GNSS+ 2019) | abstract | GPS + vision Graph-SLAM integrity, "worst-case failure slope analysis" |
| Tsuei, Soatto, Tabuada, Milam, arXiv:2110.02136 (ICRA 2021) | abstract | the EKF gives "typically inaccurate estimates of the covariance"; the inaccuracies are "systematic" |

Not found or not verified:
- A paper reporting real-data EuRoC NEES for a VIO; only the OpenVINS docs example above.
- Whether OKVIS2-X (arXiv:2510.04612) addresses covariance consistency. Its abstract does not mention uncertainty, and
  the 18 MB PDF was not fetched.
