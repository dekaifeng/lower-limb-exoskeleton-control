# Kazerooni course gait data

Professor Homayoon Kazerooni supplied these joint-angle tables as course
material (Humanoid Design and Control). The repository maintainer confirmed
his permission to use and publicly include the data on 2026-09-07. This records
the maintainer's confirmation, not the date of the original permission or an
independently reviewed license document.

- `raw/Comma_Separated_Hip_Data.txt`
- `raw/Comma_Separated_Knee_Data.txt`
- `raw/Comma_Separated_Ankle_Data.txt`

Only these three original tables are included; other course materials and
private correspondence are not published. An allowlist prevents accidental
publication of additional raw files.

Each table has 24 subject rows and 101 normalized gait samples (0–100%), in
degrees. The files have no subject metadata or measured timestamps. They are
course-provided kinematics, not measurements made on this project's device.
The original tables are preserved byte-for-byte. See [manifest.json](manifest.json)
for SHA-256 checksums and [TERMS.md](TERMS.md) for the permission boundary.

See the [workflow](../../docs/course_gait_data.md) for coordinate assumptions,
reproduction commands, and research limitations.
