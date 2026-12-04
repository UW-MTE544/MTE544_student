# MTE544 Final Exam — Take-Home Rubric

**Final exam:** 35% of the course grade, comprising **60 marks for the take-home component** and **40 marks for the oral examination**.

This rubric covers **only the take-home component (60 marks)**. The oral examination is graded separately.

> **Important — oral verification:** Take-home marks are **provisional**. During the oral examination, students may be asked to demonstrate the working simulation, modify their code, and explain their implementation, experiments, results, and conclusions. **Marks for the corresponding take-home work may be reassessed** if the student's oral answers or demonstration do not substantiate that work. The oral examination receives its own separate mark out of 40.

## Part 1 — Mecanum kinematics and motion (20 marks)

- **12 marks — Derivation and implementation:** Correct inverse-kinematics equation, implementation of the required `kinematics.py` TODOs, correct wheel ordering and geometry parameters, and uniform wheel-speed saturation.
- **4 marks — Verification:** Appropriate verification of forward/backward, lateral, and rotational motion, supported by the submitted code, report, and demonstration video.
- **4 marks — Motion experiment and analysis:** Controlled forward-versus-lateral motion comparison, ground-truth and wheel-odometry trajectories (Figure 1), documented test conditions, and meaningful interpretation of the observed odometry errors.

## Part 2 — Particle-filter investigation (25 marks)

- **8 marks — Parameter investigation:** Selection of two parameters from different categories, documentation of default and alternative values (Table 1), understanding of their roles, justification of the selected values, expected effects, and controlled one-at-a-time comparisons.
- **10 marks — Required experiments and results:** Completion and documentation of the six required navigation trials, trajectory comparisons (Figure 2), position-error comparisons (Figure 3), quantitative localization errors, and navigation outcomes (Table 2).
- **7 marks — Analysis:** Evidence-based interpretation of odometry-only versus default particle-filter performance for both goals, the effects of the two parameter changes relative to expectations, and the relationship between localization accuracy and navigation outcomes.

## Part 3 — Integrated-system understanding (10 marks)

- **6 marks — System-level discussion:** Evidence-based explanation of how errors in mecanum motion or wheel odometry propagate through localization and affect planning, control, and path execution.
- **4 marks — Limitations and improvements:** Identification and explanation of one meaningful system limitation, supported by experimental observations, and proposal of a plausible improvement.

No additional experiments, figures, or tables are required for this part.

## Report and submission (5 marks)

- **3 marks — Report quality:** Clear, concise, and well-organized presentation following the prescribed report structure, with readable and appropriately labelled figures, tables, axes, units, legends, and captions.
- **2 marks — Reproducibility and submission:** Clearly commented code, identifiable experimental configurations, relevant map and configuration files, organized CSV logs, and submission of all required files on the designated platforms. The demonstration video must follow the requirements in `README.md`.

## Submission requirements and penalties

Follow the report format, filenames, video requirements, and submission instructions in [README.md](README.md).

| Required file | LEARN (Dropbox) | Crowdmark |
|---|:---:|:---:|
| Text-searchable report (PDF) | Required | Required |
| Code and experimental data (ZIP) | Required | — |
| Demonstration video (MP4) | Required | — |

The report submitted on LEARN and Crowdmark must be identical.

The following administrative penalties may apply to the take-home mark out of 60, **without double-penalizing an issue already reflected in the section marks**:

- **−1 mark** for missing name or student ID.
- **−1 mark per additional page** beyond the 3-page report limit.
- **−1 mark per report section** exceeding its specified discussion word limit.
- **−1 mark** for failure to comply with the minimum font size of 10 pt.
- **−1 mark** for failure to comply with page size and margin requirements.
- **−1 mark** for handwritten equations.
- **−1 mark** for incorrect submission filenames.
- **−2 marks** for a report that is not a text-searchable PDF.

## General grading principles

- Partial marks are available for technically sound but incomplete work.
- Unsuccessful navigation attempts are valid experimental results when properly documented and analyzed. Successful navigation is not required in every trial to earn full experimental and analysis marks.
- Marks are awarded for the quality of the implementation, experiments, understanding, and analysis, not for obtaining a particular expected result.
- The demonstration video is supporting technical evidence. Video production quality, narration, and editing are not assessed.
- Missing or insufficient technical evidence will be reflected in the corresponding technical assessment criteria.

**Reminder:** The take-home component is marked **out of 60** and remains subject to verification during the oral examination. The oral examination is marked **separately out of 40**.