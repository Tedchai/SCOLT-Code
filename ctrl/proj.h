/******************************* PROJECT.H *******************************/
#ifndef PROJECT_H
#define PROJECT_H

#ifdef __cplusplus
	#define __CPPARGS ...
#else
	#define __CPPARGS
#endif
#undef TRUE

#include <sys/socket.h>
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <netdb.h>
//#include <pthread.h>	//?????
#include <string.h>
#include <sys/time.h>  
#include <sys/select.h>// use to select  
#include <unistd.h>
#include <assert.h>
#include <signal.h>
#include <time.h>
#include <math.h>

#include "version.h"          //???????ctrl?·Ú???????
#include "special.h"
#include "ipc_ctrl.h"
#include "con_cau.h"
#include "control.h"

#endif
