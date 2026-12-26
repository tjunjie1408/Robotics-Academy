# Worked examples and source map

The eight examples supplement the English textbook at [ce7c0a0](https://github.com/tjunjie1408/Robotics-Academy/tree/ce7c0a0). Each example has a question, a parameter control, a comparison chart, three derivation steps and definitions local to that chapter. The original reading, labs, derivations, assignment files and quiz data remain available.

The examples use deterministic calculations. The small input sets below are illustrations. The original chapter figures and Python or C++ cells identify their own data sources. Changing a slider does not recompute those figures.

| Source in the original revision | How to check the added example |
|---|---|
| [01 · SE(2) exponential](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/01_p1_rigid_body_lie_groups.qmd#L261-L273) and the chapter's se2Exp function | Use the lab defaults of 1.6 m/s and 0.30 s. Zero yaw gives (0.48, 0) m by continuity. Reversing yaw negates lateral displacement. |
| [02 · Velocity ellipsoids and DLS](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/02_p1_kinematics_and_dynamics.qmd#L170-L219) and [two-link implementation](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/02_p1_kinematics_and_dynamics.qmd#L692-L832) | With links of 1.1 and 0.9 m the absolute determinant is 0.99 times the absolute sine of the elbow angle. The product of the singular values must match. |
| [03 · Phase margin](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/03_p2_integrators_feedback_lqr.qmd#L521-L542) | Fix crossover at an illustrative 5 rad/s. Adding 0.1 s costs 0.5 rad of phase margin. |
| [04 · MPPI](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/04_p2_trajopt_mpc_contact.qmd#L550-L575) | Costs 10, 12 and 16 give shifted costs 0, 2 and 6. Their normalized weights sum to one. |
| [05 · Linear Kalman filter](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/05_p3_bayesian_filters_ekf_pf.qmd#L89-L114) | With a direct observation of 10 m, prior mean 0 m and variance 4 m², changing the measurement variance from 1 to 16 m² changes the posterior mean from 8 to 2 m. |
| [06 · Robust estimators](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/06_p3_lidar_icp_factor_graphs.qmd#L339-L348) and the sandbox's huberK | At the lab cutoff of 0.22, a residual magnitude of 0.44 gives weight 0.5. The separate real-scan figure uses a cutoff of 0.12 m. |
| [07 · Column-major storage](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/07_p4_modern_cpp_eigen.qmd#L97-L111) | For four points and 8-byte doubles, x and y of the second point start 8 bytes apart in Matrix2Xd and 32 bytes apart in MatrixX2d. |
| [08 · TTC guards](https://github.com/tjunjie1408/Robotics-Academy/blob/ce7c0a0/08_p4_ros2_realtime_f1tenth.qmd#L680-L701) | A 3 m return directly ahead at 6 m/s gives 0.5 s. At 8 degrees its lateral offset exceeds the lab's buffered half-width of 0.40 m. |

## Derivation checks

- **Chapter 1.** The diagonal term of V is sin(θ)/θ = 1 − θ²/6 + O(θ⁴). The first-order fallback in the original code is appropriate for its tiny-angle branch. For fixed forward speed and yaw rate, the Euler positions are a geometric sum of rotated steps. With step length h and turn θ, the Nth position in complex coordinates is h(1 − exp(iNθ))/(1 − exp(iθ)) when the denominator is nonzero. The points lie on a circle. This explains the qualification beside the original “spiral” description.
- **Chapter 2.** For λ > 0, expand (JᵀJ + λ²I)Jᵀ = Jᵀ(JJᵀ + λ²I). Multiplying by the two inverses shows why the standalone lesson's joint-space system and the lab's task-space system give the same raw increment. At exact extension with a horizontal inward error, Jᵀe is zero. A reachable target can still give a zero local step.
- **Chapter 5.** Both terms in the Joseph covariance update are positive semidefinite for positive semidefinite inputs, since each is a congruence transformation. Strict positivity requires additional assumptions. The scalar example uses positive variances.

## Validation

Run `node tests/lessons.test.cjs` from the repository root for the numerical boundary checks and offline KaTeX compilation. Run the README's Quarto render command to exercise the book, including its data-dependent cells. Check the local resource audit before interpreting the figures. Runtime benchmarks depend on the machine.

For a browser check, open each homepage question, change the parameter, select each derivation step and reset. In Chapter 2 select **Out of reach** in the standalone lesson or **Unreachable** in the original lab. Switching themes should leave the angles and iteration count unchanged. In a chapter quiz, try an answer without scoring, then grade it, reload and reset. The saved score should change only on grading or reset.
