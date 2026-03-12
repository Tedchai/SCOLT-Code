
//设计：与信号量有关的具体函数放在main.c中。

#include "proj.h"

struct timespec sleeptime;
short esc=0;//
void delay_linux(int msec);
void sig1(int sig);			//这里参数必须为int型

/////////////////////////////////////////////////////////////
BYTE bOutputDO_by_ctrl[do_num];
BYTE MA[ma_num];

WORD MOD[mod_num];

float v_dao[ao_num];
float SP[sp_num];
float ai_run_h[ai_num];
float ai_run_l[ai_num];
float FPA[fpa_num];
float FPB[fpb_num];

float ProcessValue[2][10];//控制回路的过程值，[0][0-4]—主回路，[1][0-4]—从回路
short loop_display=0;      //用于显示过程值的控制回路序号，在define.c中定义

//////////////////////////////////////////////////////////////
unsigned long nCircleDpu = 0;
unsigned long nCircleCtrl = 0;



//功能设计：自动控制程序死住后，不会自动重启。
//当计算机重启后，DPU、CTRL都自动开始运行。 DPU先运行，CTRL后运行。
//2015-1213 改进dpu在first_call期间ctrl中的first_call_con初值。
//          解决备用DPU接收ctrl版本号问题、
//          实现当ctrl诊断到dpu未运行时自已立即退出。
//2015-1214 解决ctrl退出后再无法重启问题。

#define   ONERUN 0x20011111   
int OneSemId;
union semun OneSemsun;		//2015-1214 由原sig1()中移至此处。

int  main(void)
{
	//DPU启动时DPU来启自控。
	//DPU停止时DPU来停自控。
	//如果DPU死住了，自控没用了。
	//DPU重启时，它将自动重启。
	sleep(7);

	key_t key;
	char* name = "/home/dpu/dd";
	int ret;
	int retRead = 0;
	unsigned long ulCtrlVersion = CTRL_VERSION;   //CTRL_VERSION: ctrl程序的版本。

	if((OneSemId=semget(ONERUN,1,IPC_CREAT|IPC_EXCL|0666))== -1)	//建立，如果没建立成，说明已存在。
	{   
		printf("another ctrl is running,can't  start  2!!!\n");   
		return   0;   
	}   


	signal(SIGINT, sig1);  //ctrl+c 本机上操作时

	signal(SIGTERM, sig1);	//kill 进程号 在其他计算机上操作时
	
    CreateDataBuffer();// 初试化指针分配内存空间

	/////////////// Start 创建Shm ////////////////////////////////////
	key = ftok( name,0);
	if(-1==key)	printf("key is %d",key);	//2015-1213, 改进代码格式.
   
	/////////////// End   创建Shm ////////////////////////////////////
	
	GetSem(key);     //2015-1214注释: 根据key创建sem_id。
    CreateShm(key);  //2007-3-15

	//2015-1213新增,为了实现备用DPU也可以读出ctrl的版本号，
	//在wait_sem( READ_B1 )语句第一次运行之前先将版本号写入共享内存B区。

	memcpy( &(shared->out_buff[24]), &ulCtrlVersion, sizeof(unsigned long) );
	
    while(1)
    {
		//向特定地址写数，超过一定时间则认为程序死，重启动。

		if(esc==1) 
		{
      		printf("\n break_1 ! ");
			break;
		}
		

		printf("\n in main sem_id is %d!",sem_id);
		
		
		//--- Start Modify 2007-0309
		ret = wait_sem( READ_B1 );	//等待可以读B1的标志

		if( -1 != ret)
		{
			retRead = ReadFromShmPart1();   //从B1读数据

			if( 0 != retRead )  
			{
				printf("\n break_2 ! ");

				delay_linux(20);
				
				break;		//如果读数据失败，则跳出While循环，结束程序。
							//通常这是由于DPU与Ctrl版本不匹配造成的。
			}

			if( FlagFromDpu[0] != 0)
			{
			    //2015-1213改进，实现在dpu处于first_call阶段时
				//ctrl中的first_call_con总为FIRST_CALL_CON_MAX.

				first_call_con = FIRST_CALL_CON_MAX;
			}
			
			nCircleCtrl++;

			printf(" before_control ");
			control();
			printf(" after_control ");

			post_sem( WRITE_B1);		//通知 DPU 可以写B1
			
			ret = wait_sem( WRITE_B2 );	//等待可以写B2的标志

			if( -1 != ret )
			{
				WriteToShmPart2();		//写B2

				post_sem( READ_B2);	//通知 DPU 可以读B2
			}
		}
		else     //2015-1213改进，实现如果DPU没启动或已停止，则ctrl立即退出。
		{
			printf("\n break_3 ! ");

			break;			//2015-1213
		}

		delay_linux(20);
		//--- End   Modify 2007-0309
    }
    
	FreeDataBuffer();

	semctl(OneSemId, 0, IPC_RMID,OneSemsun);	//退出时删除, 2015-1214由sig1()中移至此处

    return -1;
}

void delay_linux(int msec)
{
	int ret;
	sleeptime.tv_sec=0;
	sleeptime.tv_nsec=msec*1000*1000;
	ret=nanosleep(& sleeptime,&sleeptime);
	
	//if(!ret) printf("\n nanosleep return %d",ret);
}

void sig1(int sig)	//这里参数类型必须是int
{
    esc=1;
}


float min(float one,float two)
{
	if(one<=two) return one;
	else		 return two;
}

float max(float one,float two)
{
	if(one>=two) return one;
	else		 return two;
}

