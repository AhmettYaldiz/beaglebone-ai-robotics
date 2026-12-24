#include <stdio.h>
#include <string.h>

typedef struct {
    const char *name;
    const char *pin;
    int gpio;
    int value;
} Led;

int main(void)
{
    Led leds[] = {
        {"RED",    "P8_11", 75, 0},
        {"YELLOW", "P8_12", 74, 0},
        {"GREEN",  "P8_15", 99, 0}
    };

    printf("=== ROBOT PANEL TEST ===\n");
    printf("Mode: SIMULATION\n\n");

    for (int i = 0; i < 3; i++) {

        printf("Testing %s LED\n", leds[i].name);
        printf("Pin: %s\n", leds[i].pin);
        printf("Candidate GPIO: %d\n", leds[i].gpio);

        leds[i].value = 1;
        printf("LED ON: %d\n", leds[i].value);

        leds[i].value = 0;
        printf("LED OFF: %d\n\n", leds[i].value);
    }

    printf("=== BUTTON TEST ===\n");
    printf("Pin: P8_20\n");
    printf("Candidate GPIO: 190\n");

    int button = 0;
    printf("Button released: %d\n", button);

    button = 1;
    printf("Button pressed: %d\n", button);

    button = 0;
    printf("Button released: %d\n", button);

    printf("\nSimulation completed.\n");

    return 0;
}   