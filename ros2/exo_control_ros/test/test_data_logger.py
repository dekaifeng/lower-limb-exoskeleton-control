import csv

from exo_control_ros.data_logger_node import CSV_HEADER, open_csv_writer


def test_logger_writes_expected_header(tmp_path) -> None:
    path = tmp_path / "nested" / "ros_output.csv"
    stream, _ = open_csv_writer(path)
    stream.close()
    with path.open(newline="", encoding="utf-8") as saved:
        assert next(csv.reader(saved)) == list(CSV_HEADER)
