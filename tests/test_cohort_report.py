import csv

import numpy as np
import pytest
from test_course_gait import write_example_course_data

from exo_control.evaluation.cohort_report import export_cohort_report
from exo_control.trajectories.course_gait import CourseGait


def test_subject_selection_preserves_between_subject_variation(tmp_path):
    write_example_course_data(tmp_path)
    low = CourseGait(tmp_path, subject_index=0)
    high = CourseGait(tmp_path, subject_index=2)
    np.testing.assert_allclose(high.evaluate(0.3).knee - low.evaluate(0.3).knee, np.deg2rad(2))
    for invalid in (-1, 3, True, 1.5):
        with pytest.raises(ValueError, match="subject_index"):
            CourseGait(tmp_path, subject_index=invalid)


def test_cohort_report_covers_all_rows_and_records_assumptions(tmp_path):
    write_example_course_data(tmp_path / "data")
    summary = export_cohort_report(CourseGait(tmp_path / "data"), tmp_path / "report")
    with (tmp_path / "report/subject_fit_metrics.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 9
    assert {row["subject_index"] for row in rows} == {"0", "1", "2"}
    assert summary["reference_basis"] == "all_subject_rows"
    assert "not anatomically validated" in summary["coordinate_mapping_status"]
    assert summary["fit_rmse_by_joint"]["knee"]["max_deg"] < 1e-10
