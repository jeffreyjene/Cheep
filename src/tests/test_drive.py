# Cheep - Integrated Firmware Test
# Sends continuous wheel velocity commands

import serial
import time

PORT = "/dev/cheep_arduino"
BAUD_RATE = 115200

COMMAND_INTERVAL = 0.1
TEST_DURATION = 5.0


# Send a command to the Arduino
def send_command(arduino, command):

    arduino.write((command + "\n").encode())


# Read available Arduino messages
def read_messages(arduino):

    while arduino.in_waiting:

        message = arduino.readline().decode(
            errors="replace"
        ).strip()

        if message.startswith(
            ("WHEEL", "ENC", "BAT", "ERR", "WATCHDOG", "OK")
        ):
            print(message)


# Run a movement test
def test_drive(arduino, left, right):

    # Discard old telemetry accumulated while waiting
    arduino.reset_input_buffer()

    print(f"\nTesting: Left={left}, Right={right}")

    start_time = time.monotonic()

    while time.monotonic() - start_time < TEST_DURATION:

        send_command(arduino, f"VEL {left} {right}")

        read_messages(arduino)

        time.sleep(COMMAND_INTERVAL)

    send_command(arduino, "STOP")

    print("Test complete - motors stopped")

    time.sleep(1)

    read_messages(arduino)


# Main program
def main():

    with serial.Serial(PORT, BAUD_RATE, timeout=0.02) as arduino:

        try:

            print("Waiting for Arduino initialization...")

            # Opening the serial port may reset the Nano
            time.sleep(8)

            arduino.reset_input_buffer()

            while True:

                print("\nCheep Motor Test")
                print("1 - Forward 0.10 m/s")
                print("2 - Forward 0.20 m/s")
                print("3 - Forward 0.30 m/s")
                print("4 - Backward 0.20 m/s")
                print("5 - Rotate left")
                print("6 - Rotate right")
                print("0 - Exit")

                choice = input("Select test: ")

                if choice == "1":
                    test_drive(arduino, 0.10, 0.10)

                elif choice == "2":
                    test_drive(arduino, 0.20, 0.20)

                elif choice == "3":
                    test_drive(arduino, 0.30, 0.30)

                elif choice == "4":
                    test_drive(arduino, -0.20, -0.20)

                elif choice == "5":
                    test_drive(arduino, -0.20, 0.20)

                elif choice == "6":
                    test_drive(arduino, 0.20, -0.20)

                elif choice == "0":
                    break

                else:
                    print("Invalid selection")

        except KeyboardInterrupt:

            print("\nTest interrupted")

        finally:

            send_command(arduino, "STOP")
            print("Stop command sent")


if __name__ == "__main__":
    main()