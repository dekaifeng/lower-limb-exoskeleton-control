#include "exo_control/exo_controller.h"
#include "default_parameters.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_CAPACITY 1024
#define EXPECTED_HEADER                                                               \
    "time_s,hip_rad,hip_velocity_rad_s,hip_acceleration_rad_s2,"                       \
    "knee_reference_rad,knee_reference_velocity_rad_s,"                               \
    "knee_reference_acceleration_rad_s2,knee_measured_rad,"                           \
    "knee_measured_velocity_rad_s"

static void usage(const char *program)
{
    (void)fprintf(stderr,
                  "Usage: %s --controller none|pd|inverse_dynamics "
                  "--input INPUT.csv --output OUTPUT.csv\n",
                  program);
}

static int parse_mode(const char *text, exo_control_mode_t *mode)
{
    if (strcmp(text, "none") == 0) {
        *mode = EXO_CONTROL_NONE;
    } else if (strcmp(text, "pd") == 0) {
        *mode = EXO_CONTROL_PD;
    } else if (strcmp(text, "inverse_dynamics") == 0) {
        *mode = EXO_CONTROL_INVERSE_DYNAMICS;
    } else {
        return 0;
    }
    return 1;
}

static void strip_line_ending(char *line)
{
    size_t length = strlen(line);
    while (length > 0U && (line[length - 1U] == '\n' || line[length - 1U] == '\r')) {
        line[length - 1U] = '\0';
        --length;
    }
}

static int parse_row(
    const char *line,
    double *time,
    exo_reference_state_t *reference,
    exo_measurement_state_t *measurement)
{
    char trailing;
    const int converted = sscanf(
        line,
        "%lf,%f,%f,%f,%f,%f,%f,%f,%f%c",
        time,
        &reference->hip,
        &reference->hip_velocity,
        &reference->hip_acceleration,
        &reference->knee,
        &reference->knee_velocity,
        &reference->knee_acceleration,
        &measurement->knee,
        &measurement->knee_velocity,
        &trailing);
    return converted == 9 && isfinite(*time) != 0;
}

int main(int argc, char **argv)
{
    const char *controller_text = NULL;
    const char *input_path = NULL;
    const char *output_path = NULL;
    exo_control_mode_t mode = EXO_CONTROL_NONE;
    exo_model_parameters_t model = EXO_DEFAULT_MODEL_PARAMETERS;
    exo_controller_config_t config = EXO_DEFAULT_CONTROLLER_CONFIG;
    exo_controller_t controller;
    FILE *input;
    FILE *output;
    char line[LINE_CAPACITY];
    int index;
    unsigned long line_number = 1UL;

    for (index = 1; index + 1 < argc; index += 2) {
        if (strcmp(argv[index], "--controller") == 0) {
            controller_text = argv[index + 1];
        } else if (strcmp(argv[index], "--input") == 0) {
            input_path = argv[index + 1];
        } else if (strcmp(argv[index], "--output") == 0) {
            output_path = argv[index + 1];
        } else {
            usage(argv[0]);
            return 2;
        }
    }
    if (index != argc || controller_text == NULL || input_path == NULL || output_path == NULL ||
        !parse_mode(controller_text, &mode)) {
        usage(argv[0]);
        return 2;
    }
    if (exo_controller_init(&controller, mode, &model, &config) != EXO_STATUS_OK) {
        (void)fprintf(stderr, "Failed to initialize controller\n");
        return 3;
    }

    input = fopen(input_path, "r");
    if (input == NULL) {
        (void)fprintf(stderr, "Cannot open input '%s': %s\n", input_path, strerror(errno));
        return 4;
    }
    if (fgets(line, (int)sizeof(line), input) == NULL) {
        (void)fprintf(stderr, "Input CSV is empty\n");
        (void)fclose(input);
        return 5;
    }
    strip_line_ending(line);
    if (strcmp(line, EXPECTED_HEADER) != 0) {
        (void)fprintf(stderr, "Input CSV header does not match the required schema\n");
        (void)fclose(input);
        return 5;
    }
    output = fopen(output_path, "w");
    if (output == NULL) {
        (void)fprintf(stderr, "Cannot open output '%s': %s\n", output_path, strerror(errno));
        (void)fclose(input);
        return 4;
    }
    (void)fprintf(output, "%s,c_assistance_torque_nm\n", EXPECTED_HEADER);

    while (fgets(line, (int)sizeof(line), input) != NULL) {
        double time;
        exo_reference_state_t reference;
        exo_measurement_state_t measurement;
        exo_real_t torque;
        exo_status_t status;

        ++line_number;
        strip_line_ending(line);
        if (!parse_row(line, &time, &reference, &measurement)) {
            (void)fprintf(stderr, "Invalid or non-finite CSV row at line %lu\n", line_number);
            (void)fclose(output);
            (void)fclose(input);
            return 6;
        }
        status = exo_controller_step(&controller, &reference, &measurement, &torque);
        if (status != EXO_STATUS_OK || isfinite((double)torque) == 0) {
            (void)fprintf(stderr, "Controller rejected row at line %lu\n", line_number);
            (void)fclose(output);
            (void)fclose(input);
            return 7;
        }
        (void)fprintf(output, "%s,%.9g\n", line, (double)torque);
    }
    if (ferror(input) != 0 || fclose(output) != 0 || fclose(input) != 0) {
        (void)fprintf(stderr, "CSV file I/O failed\n");
        return 8;
    }
    return 0;
}
