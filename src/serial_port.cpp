/****************************************************************************
 *
 *   Copyright (c) 2014 MAVlink Development Team. All rights reserved.
 *   Author: Trent Lukaczyk, <aerialhedgehog@gmail.com>
 *           Jaycee Lock,    <jaycee.lock@gmail.com>
 *           Lorenz Meier,   <lm@inf.ethz.ch>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file serial_port.cpp
 *
 * @brief Serial interface functions
 *
 * Functions for opening, closing, reading and writing via serial ports
 *
 * @author Trent Lukaczyk, <aerialhedgehog@gmail.com>
 * @author Jaycee Lock,    <jaycee.lock@gmail.com>
 * @author Lorenz Meier,   <lm@inf.ethz.ch>
 *
 */


// ------------------------------------------------------------------------------
//   Includes
// ------------------------------------------------------------------------------
#include <sys/ioctl.h> //ioctl() call defenitions
#include "serial_port.h"

// Linux-specific custom baud rate support (BOTHER + termios2), used for
// non-standard rates that have no POSIX termios B* constant (e.g. 9200).
// Not including <asm/termios.h> directly since it redefines struct termios
// and conflicts with the glibc <termios.h> already pulled in above.
#if defined(__linux__)
#ifndef BOTHER
#define BOTHER  0010000
#endif
#ifndef CBAUD
#define CBAUD   0010017
#endif
#ifndef TCGETS2
#define TCGETS2 0x542A
#endif
#ifndef TCSETS2
#define TCSETS2 0x542B
#endif

struct termios2 {
	tcflag_t c_iflag;
	tcflag_t c_oflag;
	tcflag_t c_cflag;
	tcflag_t c_lflag;
	cc_t     c_line;
	cc_t     c_cc[19];
	speed_t  c_ispeed;
	speed_t  c_ospeed;
};
#endif


// ----------------------------------------------------------------------------------
//   Serial Port Manager Class
// ----------------------------------------------------------------------------------

// ------------------------------------------------------------------------------
//   Con/De structors
// ------------------------------------------------------------------------------
Serial_Port::
Serial_Port(const char *uart_name_ , int baudrate_)
{
	initialize_defaults();
	uart_name = uart_name_;
	baudrate  = baudrate_;
}

Serial_Port::
Serial_Port()
{
	initialize_defaults();
}

Serial_Port::
~Serial_Port()
{
	// destroy mutex
	pthread_mutex_destroy(&lock);
}

void
Serial_Port::
initialize_defaults()
{
	// Initialize attributes
	debug  = false;
	fd     = -1;
	is_open = false;

	uart_name = (char*)"/dev/ttyUSB0";
	baudrate  = 57600;
	mav_channel = MAVLINK_COMM_0;

	// Start mutex
	int result = pthread_mutex_init(&lock, NULL);
	if ( result != 0 )
	{
		printf("\n mutex init failed\n");
		throw 1;
	}
}


// ------------------------------------------------------------------------------
//   Read from Serial
// ------------------------------------------------------------------------------
int
Serial_Port::
read_message(std::queue<mavlink_message_t> &message)
{
	uint8_t          cp;
	mavlink_status_t status;
	uint8_t          msgReceived = false;

	// --------------------------------------------------------------------------
	//   READ FROM PORT
	// --------------------------------------------------------------------------

	// this function locks the port during read
	int result = _read_port(cp);

	// --------------------------------------------------------------------------
	//   PARSE MESSAGE
	// --------------------------------------------------------------------------
	mavlink_message_t buf_message;
	if (result > 0){
		
		for(int i=0; i<result; i++)
		{
			// the parsing
			// msgReceived = mavlink_parse_char(MAVLINK_COMM_1, cp, &message, &status);
			msgReceived = mavlink_parse_char(mav_channel, serial_read_buf[i], &buf_message, &status);

			if(msgReceived){
				message.push(buf_message);
				msgReceived = false;
				// printf("%s got msg id: %d\n", __func__, buf_message.msgid);
			}

		}
	}
	// Couldn't read from port
	else
	{
		fprintf(stderr, "[SERIAL] ERROR: Could not read from fd %d, %s\n", fd, uart_name);
	}

	// Done!
	
	if(message.empty()) msgReceived = false;
	else msgReceived = true;

	return msgReceived;
}
int Serial_Port::read_message(char *buf, uint16_t len)
{
    // --------------------------------------------------------------------------
    //   READ FROM PORT
    // --------------------------------------------------------------------------
    // this function locks the port during read
    return _read_port(buf, 256);
}
int Serial_Port::_read_port(char *buf, uint16_t len)
{
    // Lock
    // pthread_mutex_lock(&lock);
    int result = read(fd, buf, len);
    // Unlock
    // pthread_mutex_unlock(&lock);
    return result;
}
// ------------------------------------------------------------------------------
//   Write to Serial
// ------------------------------------------------------------------------------
int
Serial_Port::
write_message(const mavlink_message_t &message)
{
	char buf[300];

	// Translate message to buffer
	unsigned len = mavlink_msg_to_send_buffer((uint8_t*)buf, &message);

	// Write buffer to serial port, locks port while writing
	int bytesWritten = _write_port(buf,len);

	return bytesWritten;
}



void Serial_Port::handle_quit( int sig )
{
    try {
        stop();

    } catch (int error) {
        fprintf(stderr, "Warning, could not stop serial port\n");
    }
}
void Serial_Port::set_mav_channel(int _ch){
	mav_channel = _ch;
}
int Serial_Port::get_mav_channel(){
	return mav_channel;
}
void Serial_Port::set_mav_version(int _ver){
	mav_ver = _ver;
	mavlink_set_proto_version(mav_channel, mav_ver);
}
int Serial_Port::get_mav_version(){
	return mav_ver;
}

// ------------------------------------------------------------------------------
//   Helper Function - Open Serial Port File Descriptor
// ------------------------------------------------------------------------------
// Where the actual port opening happens, returns file descriptor 'fd'
int
Serial_Port::
_open_port(const char* port)
{
	// Open serial port
	// O_RDWR - Read and write
	// O_NOCTTY - Ignore special chars like CTRL-C
	fd = open(port, O_RDWR | O_NOCTTY | O_NDELAY);

	// Check for Errors
	if (fd == -1)
	{
		/* Could not open the port. */
		return(-1);
	}

	// Finalize
	else
	{
		fcntl(fd, F_SETFL, 0);
	}

	// Done!
	return fd;
}

// ------------------------------------------------------------------------------
//   Helper Function - Setup Serial Port
// ------------------------------------------------------------------------------
// Sets configuration, flags, and baud rate
bool
Serial_Port::
_setup_port(int baud, int data_bits, int stop_bits, bool parity, bool hardware_control)
{
	// Check file descriptor
	if(!isatty(fd))
	{
		fprintf(stderr, "\nERROR: file descriptor %d is NOT a serial port\n", fd);
		return false;
	}

	// Read file descritor configuration
	struct termios  config;
	if(tcgetattr(fd, &config) < 0)
	{
		fprintf(stderr, "\nERROR: could not read configuration of fd %d\n", fd);
		return false;
	}

	// Input flags - Turn off input processing
	// convert break to null byte, no CR to NL translation,
	// no NL to CR translation, don't mark parity errors or breaks
	// no input parity check, don't strip high bit off,
	// no XON/XOFF software flow control
	config.c_iflag &= ~(IGNBRK | BRKINT | ICRNL |
						INLCR | PARMRK | INPCK | ISTRIP | IXON);

	// Output flags - Turn off output processing
	// no CR to NL translation, no NL to CR-NL translation,
	// no NL to CR translation, no column 0 CR suppression,
	// no Ctrl-D suppression, no fill characters, no case mapping,
	// no local output processing
	config.c_oflag &= ~(OCRNL | ONLCR | ONLRET |
						 ONOCR | OFILL | OPOST);

	#ifdef OLCUC
		config.c_oflag &= ~OLCUC;
	#endif

	#ifdef ONOEOT
		config.c_oflag &= ~ONOEOT;
	#endif

	// No line processing:
	// echo off, echo newline off, canonical mode off,
	// extended input processing off, signal chars off
	config.c_lflag &= ~(ECHO | ECHONL | ICANON | IEXTEN | ISIG);

	// Turn off character processing
	// clear current char size mask, no parity checking,
	// no output processing, force 8 bit input
	config.c_cflag &= ~(CSIZE | PARENB);
	config.c_cflag |= CS8;

	// One input byte is enough to return from read()
	// Inter-character timer off
	config.c_cc[VMIN]  = 1;
	config.c_cc[VTIME] = 10; // was 0

	// Get the current options for the port
	////struct termios options;
	////tcgetattr(fd, &options);

	// Apply baudrate
	switch (baud)
	{
		case 1200:
			if (cfsetispeed(&config, B1200) < 0 || cfsetospeed(&config, B1200) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;
		case 1800:
			cfsetispeed(&config, B1800);
			cfsetospeed(&config, B1800);
			break;
		case 9600:
			cfsetispeed(&config, B9600);
			cfsetospeed(&config, B9600);
			break;
		case 19200:
			cfsetispeed(&config, B19200);
			cfsetospeed(&config, B19200);
			break;
		case 38400:
			if (cfsetispeed(&config, B38400) < 0 || cfsetospeed(&config, B38400) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;
		case 57600:
			if (cfsetispeed(&config, B57600) < 0 || cfsetospeed(&config, B57600) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;
		case 115200:
			if (cfsetispeed(&config, B115200) < 0 || cfsetospeed(&config, B115200) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;

		// These two non-standard (by the 70'ties ) rates are fully supported on
		// current Debian and Mac OS versions (tested since 2010).
		case 460800:
			if (cfsetispeed(&config, B460800) < 0 || cfsetospeed(&config, B460800) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;
		case 921600:
			if (cfsetispeed(&config, B921600) < 0 || cfsetospeed(&config, B921600) < 0)
			{
				fprintf(stderr, "\nERROR: Could not set desired baud rate of %d Baud\n", baud);
				return false;
			}
			break;
		default:
		{
			// Non-standard rate with no POSIX B* constant (e.g. 9200):
			// fall back to Linux's BOTHER + termios2 ioctl interface,
			// which takes the baud rate as a plain integer.
#if defined(__linux__)
			struct termios2 tio2;
			if (ioctl(fd, TCGETS2, &tio2) < 0)
			{
				fprintf(stderr, "\nERROR: could not read termios2 configuration of fd %d\n", fd);
				return false;
			}

			tio2.c_iflag = config.c_iflag;
			tio2.c_oflag = config.c_oflag;
			tio2.c_lflag = config.c_lflag;
			tio2.c_cflag = (config.c_cflag & ~CBAUD) | BOTHER;
			tio2.c_ispeed = baud;
			tio2.c_ospeed = baud;
			for (int i = 0; i < 19; ++i)
			{
				tio2.c_cc[i] = config.c_cc[i];
			}

			if (ioctl(fd, TCSETS2, &tio2) < 0)
			{
				fprintf(stderr, "\nERROR: Desired custom baud rate %d could not be set, aborting.\n", baud);
				return false;
			}

			// Read back what the driver actually applied -- some USB-serial
			// chips silently snap an arbitrary rate to the nearest one their
			// clock divider supports, so this may differ from `baud`.
			struct termios2 tio2_check;
			if (ioctl(fd, TCGETS2, &tio2_check) == 0)
			{
				fprintf(stderr, "INFO: custom baud requested %d, driver reports ispeed=%u ospeed=%u\n",
						baud, tio2_check.c_ispeed, tio2_check.c_ospeed);
			}

			return true;
#else
			fprintf(stderr, "ERROR: Desired baud rate %d could not be set, aborting.\n", baud);
			return false;
#endif
		}
			break;
	}

	// Finally, apply the configuration
	if(tcsetattr(fd, TCSAFLUSH, &config) < 0)
	{
		fprintf(stderr, "\nERROR: could not set configuration of fd %d\n", fd);
		return false;
	}

	return true;
}



// ------------------------------------------------------------------------------
//   Read Port with Lock
// ------------------------------------------------------------------------------
int
Serial_Port::
_read_port(uint8_t &cp)
{

	// Lock
	pthread_mutex_lock(&lock);

	// int result = read(fd, &cp, 1);
	int result = read(fd, &serial_read_buf, serial_read_buf_size);
	// printf("%s len: %d \n", __func__, result);

	// Unlock
	pthread_mutex_unlock(&lock);

	return result;
}


// ------------------------------------------------------------------------------
//   Write Port with Lock
// ------------------------------------------------------------------------------
// int
// Serial_Port::
// _write_port(char *buf, unsigned len)
// {

// 	// Lock
// 	// pthread_mutex_lock(&lock);

// 	// Write packet via serial link
// 	const int bytesWritten = static_cast<int>(write(fd, buf, len));

// 	// Wait until all data has been written
// 	tcdrain(fd);

// 	// Unlock
// 	// pthread_mutex_unlock(&lock);


// 	return bytesWritten;
// }
int Serial_Port::_write_port(char *buf, unsigned len)
{
    struct pollfd pfd;
    pfd.fd = fd;
    pfd.events = POLLOUT;
    int bytesWritten = -1;
    // Poll cho đến khi file descriptor sẵn sàng để ghi
    while (poll(&pfd, 1, -1) > 0) {
        if (pfd.revents & POLLOUT) {
            bytesWritten = static_cast<int>(write(fd, buf, len));
            break;
        }
    }
	return bytesWritten;
}
int Serial_Port::write_buf(uint8_t *buf, uint16_t len)
{
    int bytesWritten = _write_port((char *)buf, len);
    return bytesWritten;
}
void Serial_Port::open_serial()
{
    // --------------------------------------------------------------------------
    //   OPEN PORT
    // --------------------------------------------------------------------------
    printf("OPEN PORT\n");
    fd = _open_port(uart_name);

    // Check success
    if (fd == -1) {
        printf("failure, could not open port.\n");
        throw EXIT_FAILURE;
    }

    // --------------------------------------------------------------------------
    //   SETUP PORT
    // --------------------------------------------------------------------------
    bool success = _setup_port(baudrate, 8, 1, false, false);

    // --------------------------------------------------------------------------
    //   CHECK STATUS
    // --------------------------------------------------------------------------
    if (!success) {
        printf("failure, could not configure port.\n");
        throw EXIT_FAILURE;
    }

    if (fd <= 0) {
        printf("Connection attempt to port %s with %d baud, 8N1 failed, exiting.\n", uart_name, baudrate);
        throw EXIT_FAILURE;
    }

    // --------------------------------------------------------------------------
    //   CONNECTED!
    // --------------------------------------------------------------------------
    printf("Connected to %s with %d baud, 8 data bits, no parity, 1 stop bit (8N1)\n", uart_name, baudrate);
    lastStatus.packet_rx_drop_count = 0;
    // --------------------------------------------------------------------------
    //   CONTROL DTR & RTS
    // --------------------------------------------------------------------------
#if ENABLE_DTR_RTS
printf("Set DTR/RTS\n");
	reset();
#else
	if(is_use_dtr_rts){
		printf("Set DTR/RTS\n");
		reset();
	}
#endif
    // --------------------------------------------------------------------------
    //   FOOTER
    // --------------------------------------------------------------------------
    status = SERIAL_PORT_OPEN;
	lastStatus.packet_rx_drop_count = 0;
	is_open = true;
    printf("\n");
}
void Serial_Port::boot_serial()
{
		printf("OPEN PORT\n");
        fd = _open_port(uart_name);

        // Check success
        if (fd == -1) {
            printf("failure, could not open port.\n");
            throw EXIT_FAILURE;
        }

        // --------------------------------------------------------------------------
        //   SETUP PORT
        // --------------------------------------------------------------------------
        bool success = _setup_port(baudrate, 8, 1, true, false);

        // --------------------------------------------------------------------------
        //   CHECK STATUS
        // --------------------------------------------------------------------------
        if (!success) {
            printf("failure, could not configure port.\n");
            throw EXIT_FAILURE;
        }

        if (fd <= 0) {
            printf("Connection attempt to port %s with %d baud, 8N1 failed, exiting.\n", uart_name, baudrate);
            throw EXIT_FAILURE;
        }

        // --------------------------------------------------------------------------
        //   CONNECTED!
        // --------------------------------------------------------------------------
        printf("Connected to %s with %d baud, 8 data bits, even parity, 1 stop bit (8N1)\n", uart_name, baudrate);
        lastStatus.packet_rx_drop_count = 0;
        // --------------------------------------------------------------------------
        //   CONTROL DTR & RTS
        // --------------------------------------------------------------------------
        boot();
        printf("Go in bootloader mode\n");
        // --------------------------------------------------------------------------
        //   FOOTER
        // --------------------------------------------------------------------------
        status = SERIAL_PORT_BOOT;
        printf("\n");
}
void Serial_Port::open_serial(Serial_Mode mode)
{
    if (mode == Serial_Port::RUNNING_MODE)
    {
        open_serial();
    }
    else
    {
        boot_serial();
    }
    
    
}
// ------------------------------------------------------------------------------
//   Close Serial Port
// ------------------------------------------------------------------------------
void Serial_Port::close_serial()
{
    printf("\nCLOSE PORT\n");
    int result = close(fd);

    if ( result ) {
        fprintf(stderr, "WARNING: Error on port close (%i)\n", result );
    }
	is_open = false;
    status = SERIAL_PORT_CLOSED;
    printf("\n");
}

void Serial_Port::_set_boot(bool level)
{
    int RTS_flag = TIOCM_RTS;

    if (level)
    {
        ioctl(fd, TIOCMBIS, &RTS_flag); //Set RTS pin
    }
    else
    {
        ioctl(fd, TIOCMBIC, &RTS_flag); //Set RTS pin
    }
}
void Serial_Port::_set_reset(bool level)
{
    int DTR_flag = TIOCM_DTR;
    if (level)
    {
        ioctl(fd, TIOCMBIS, &DTR_flag); //Set RTS pin
    }
    else
    {
        ioctl(fd, TIOCMBIC, &DTR_flag); //Set RTS pin
    }
}
bool Serial_Port::boot()
{

    _set_boot(true);
    _set_reset(true);
    usleep(100000);
    _set_reset(false);
    usleep(100000);

    return true;

}

bool Serial_Port::reset()
{

    _set_boot(false);
    _set_reset(true);
    usleep(100000);
    _set_reset(false);
    return true;
    
}


