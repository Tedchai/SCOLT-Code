#include "ipc_ctrl.h"
#include <sys/time.h>	//用于支持gettimeofday

union semun sunion;
int  shm_id;
int  sem_id;
shm* shared;

static struct timeval	tv_start, tv_stop;

void CreateShm(key_t key)
{
	shm_id=Shmget(key,sizeof(shm),IPC_CREAT);	
	 printf("\n shm_id is %d!",shm_id);
	if(shm_id==-1)
	{
		perror("shmget error");
		return;
	}
	
	shared=(shm*)Shmat(shm_id,NULL,0);
}

void GetSem(key_t key)
{
	sem_id=semget(key, 0, 0666);
	printf("\n in GetSem semid is %d",sem_id);
}

int wait_sem(int semnum)
{
	struct sembuf sb;
	int ret = -1;

	sb.sem_num = semnum;
	sb.sem_op  = -1;
	sb.sem_flg = 0;//SEM_UNDO=4096,2048;

	ret = semop(sem_id,&sb,1);

	if( -1 == ret )
	{
		printf(" wait_sem_error ");
	}

	return ret;
}

int post_sem(int semnum)
{
	struct sembuf sb;
	int ret = -1;

	sb.sem_num = semnum;
	sb.sem_op  = 1;
	sb.sem_flg = 0;

	ret = semop(sem_id,&sb,1);

	if( -1 == ret )
	{
		printf(" post_sem_error ");
	}

	return ret;
}

int Semctl(int id, int semnum, int cmd, union semun arg)
{
	int rt;
	
	if ( (rt = semctl(id, semnum, cmd, arg)) == -1)
	printf("semctl error");
		
	return(rt);
}

int SetSem(int cmd, int value)
{
	int ret = -1;
	sunion.val = value;
	ret = Semctl(sem_id, cmd, SETVAL,sunion);
	return ret;
}


int Semget(key_t key, int nsems, int flag)
{
	int		rc;

	if ( (rc = semget(key, nsems, flag)) == -1)
		printf("semget error");
	return(rc);
}

int Shmget(key_t key, size_t size, int flags)
{
	int		rc;

	printf("\n in Shmget key size flags %d %d %d ",key,size,flags);

	if ( (rc = shmget(key, size, flags)) == -1)
	printf("\n shmget error");

	return(rc);
}

void * Shmat(int id, const void *shmaddr, int flags)
{
	void	*ptr;

	if ( (ptr = shmat(id, shmaddr, flags)) == (void *) -1)
	printf("shmat error");

	return(ptr);
}

void Shmdt(const void *shmaddr)
{
	if (shmdt(shmaddr) == -1)
	printf("shmdt error");
}

void Shmctl(int id, int cmd, struct shmid_ds *buff)
{
	if (shmctl(id, cmd, buff) == -1)
	printf("shmctl error");
}

///////////////////////////////////////////////////////////

int start_time(void)
{
	return(gettimeofday(&tv_start, NULL));
}

double stop_time(void)
{
	double	clockus;

	if (gettimeofday(&tv_stop, NULL) == -1)
		return(0.0);
	tv_sub(&tv_stop, &tv_start);
	clockus = tv_stop.tv_sec * 1000000.0 + tv_stop.tv_usec;
	printf("time is %f",clockus);
	return(clockus);
}

void tv_sub(struct timeval *out, struct timeval *in)
{
	if ( (out->tv_usec -= in->tv_usec) < 0) {
		--out->tv_sec;
		out->tv_usec += 1000000;
	}
	out->tv_sec -= in->tv_sec;
}

/*
void delete()
{
	semctl(id,0,IPC_RMID,0);
	shmctl();
}*/

///////////////////////////////////////////////////////
int sleep_us(unsigned int nusecs)
{
	struct timeval	tval;

	if (nusecs == 0)
		return(0);

	for ( ; ; ) {
		tval.tv_sec = nusecs / 1000000;
		tval.tv_usec = nusecs % 1000000;
		if (select(0, NULL, NULL, NULL, &tval) == 0)
			return(0);		/* all OK */
		
		if (errno != EINTR)
			return(-1);
		
	}
}

void Sleep_us(unsigned int nusecs)
{
	if (sleep_us(nusecs) == -1)
		printf("sleep_us error");
}


