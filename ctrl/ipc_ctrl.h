#ifndef	IPC_h
#define	IPC_h

#include <stdio.h>
#include <unistd.h>
#include <signal.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <sys/sem.h>
//IPC: 进程间通信

#include <sys/stat.h>
#include <sys/mman.h>
#include <string.h>

#define WRITE_B1	0
#define READ_B1		1  
#define WRITE_B2	2
#define READ_B2		3

#define IPC_DIR_NAME  "/home/dpu/dd"	

//判断Linux内核定没定义semun结构
#if defined(__GNU_LIBRARY__)&&! defined(_SEM_SEMUN_UNDEFINED)
#else

union semun {				/* define union for semctl() */
  int				val;
  struct semid_ds	*buf;
  unsigned short	*array;
  struct seminfo	*__buf;
};

#endif

extern union semun sunion;

extern	int shm_id;
extern	int sem_id;


typedef struct{	
  char	in_buff[1024*900];
  char	out_buff[1024*100];
}shm;

extern shm*  shared;

int wait_sem(int semnum);
int post_sem(int semnum);
int Semctl(int id, int semnum, int cmd, union semun arg);
int SetSem(int cmd, int value);
int Semget(key_t key, int nsems, int flag);

int Shmget(key_t key, size_t size, int flags);
void * Shmat(int id, const void *shmaddr, int flags);
void Shmdt(const void *shmaddr);
void Shmctl(int id, int cmd, struct shmid_ds *buff);
int start_time(void);
double stop_time(void);
void tv_sub(struct timeval *out, struct timeval *in);
int sleep_us(unsigned int nusecs);
void Sleep_us(unsigned int nusecs);

void CreateShm(key_t key);
void GetSem(key_t key);

#endif
