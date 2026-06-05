CC = gcc
CFLAGS = -Wall -std=gnu99

all:
	$(CC) $(CFLAGS) -o imu_logger imu_logger.c -lm -li2c

clean:
	rm -f imu_logger