/*********************************************************/
#include "proj.h"
////////////////////////////////////////////////////////////////////////////

#define OFFSET_AIPOINT	1024
#define OFFSET_AOPOINT  1024*150
#define OFFSET_DIPOINT  1024*200
#define OFFSET_DOPOINT  1024*300

#define OFFSET_LOOPCFG	1024*400
#define OFFSET_LOOPPARA	1024*450
#define OFFSET_XZ		1024*500
#define OFFSET_IDS		1024*550
#define OFFSET_PIDLOOP	1024*600
#define OFFSET_FZLOOP	1024*650
#define OFFSET_ZXQ		1024*700

#define OFFSET_MA		1024*800
#define OFFSET_MOD		1024*801
#define OFFSET_SP		1024*802
#define OFFSET_FPA		1024*803
#define OFFSET_FPB		1024*804

#define OFFSET_RUN_HIGH	1024*820
#define OFFSET_RUN_LOW	1024*824
/////////////////////////////////////////////////////////////////

#define POS_MA				1024
#define POS_MOD				1024*2
#define POS_SP				1024*3
#define POS_LOOPWARN		1024*4
#define POS_PROCESS_VALUE   1024*5
#define POS_FPA             1024*6     //2017-03-30 add
#define POS_FPB             1024*7     //2017-03-30 add

#define POS_V_DO			1024*10
#define POS_B_OUTPUT_DO		1024*12
#define POS_V_AO			1024*14
#define POS_ZXQ_DAO			1024*16
#define POS_V_DI			1024*18

#define POS_V_AI			1024*30
#define POS_RUN_HIGH        1024*34
#define POS_RUN_LOW         1024*38
#define POS_ZXQ_DD			1024*42
#define POS_RET_AI          1024*46     //2017-03-30 add
#define POS_RET_DI          1024*50     //2018-07-13 add

#define TYPE_V_ZXQDD  	53


long FlagFromDpu[64];
long FlagToDpu[64];
short loopwarn[loop_num];
BYTE btmp_for_send[1024];
float ftmp_for_send[1024];
short stmp_for_send[1024];    //2017-03-30 add

int ReadFromShmPart1()
{
	int i;
	int nYear, nMonth, nDay; //版本号中的年月日

//	start_time();

	printf("1");

	memcpy( &FlagFromDpu[0], &(shared->in_buff[0]), 64*sizeof(long) );


	//start add 2011-0905 增加程序版本号（用年月日表示）, 
	//Ctrl如果发现版本号不同则立即退出。
	nYear  = FlagFromDpu[3];
	nMonth = FlagFromDpu[4];
	nDay   = FlagFromDpu[5];

	if( (2011 != nYear) || ( 9 != nMonth) || ( 5 != nDay) )
	{
		return -1;  //如果版本号错误
	}
	//start add 2011-0905


	memcpy( &aipoint[0], &(shared->in_buff[OFFSET_AIPOINT]),	ai_num*sizeof(AIPOINT));

//	printf("\n aipoint[0].wType=%d ",aipoint[0].wType);
	printf("2");
	memcpy( &aopoint[0], &(shared->in_buff[OFFSET_AOPOINT]),	ao_num*sizeof(AOPOINT));
	
	printf("3");
	memcpy( &dipoint[0], &(shared->in_buff[OFFSET_DIPOINT]),	di_num*sizeof(DIPOINT));
	
	printf("4");
	memcpy( &dopoint[0], &(shared->in_buff[OFFSET_DOPOINT]),	do_num*sizeof(DOPOINT));

	printf("5");
	memcpy( &loop[0],	 &(shared->in_buff[OFFSET_LOOPCFG]),	loop_num * sizeof(LOOP));
	
	printf("\n loop[6].wCutWarn=%d  ",loop[6].wCutWarn);

	memcpy( &looppara[0],&(shared->in_buff[OFFSET_LOOPPARA]),	loop_num * sizeof(LOOPPARA));
	//以上放开无问题

	printf("7");
	memcpy( &xz[0],		 &(shared->in_buff[OFFSET_XZ]),			xz_num * sizeof(XZ));
	printf("8");
	memcpy( &ids[0],	 &(shared->in_buff[OFFSET_IDS]),		ids_num * sizeof(IDS));

	printf("9");
	memcpy( &pidloop[0], &(shared->in_buff[OFFSET_PIDLOOP]),	pidloop_num * sizeof(PIDLOOP));
	printf("10");
	memcpy( &fzloop[0],  &(shared->in_buff[OFFSET_FZLOOP]),		fzloop_num * sizeof(FZLOOP));
	
	//调试记录，下行中曾出现过错误：zxq不能写成&zxq。
	printf("11");
	memcpy( zxq,		 &(shared->in_buff[OFFSET_ZXQ]),		sizeof(ZXQ));


	printf("12");
	memcpy( &MA[0],		&(shared->in_buff[OFFSET_MA]),	ma_num* sizeof(BYTE));
	printf("13");
	memcpy( &MOD[0],	&(shared->in_buff[OFFSET_MOD]),	mod_num * sizeof(unsigned short));
	printf("14");
	memcpy( &SP[0],		&(shared->in_buff[OFFSET_SP]),	sp_num* sizeof(float));
	memcpy( &ai_run_h[0], &(shared->in_buff[OFFSET_RUN_HIGH]), ai_num* sizeof(float));
	memcpy( &ai_run_l[0], &(shared->in_buff[OFFSET_RUN_LOW]), ai_num* sizeof(float));

	printf("15");
	memcpy( &FPA[0],	&(shared->in_buff[OFFSET_FPA]),	fpa_num* sizeof(float));
	printf("16");
	memcpy( &FPB[0],	&(shared->in_buff[OFFSET_FPB]),	fpb_num* sizeof(float));
	
	printf("17");
	
	for(i=0;i<do_num;i++)
	{
		bOutputDO_by_ctrl[i] = 0;
	}

	loop_display = (short)FlagFromDpu[2];

	printf("\n -------- in ctrl_read_B1, -- %ld --, loop_display = %d ", 
			FlagFromDpu[1], loop_display );

//	stop_time( );

	return 0;
}

int WriteToShmPart2()
{
	int i;
	int k;
	short sType;

//	start_time();

	FlagToDpu[1] = FlagFromDpu[1];

	FlagToDpu[6] = CTRL_VERSION;     //CTRL_VERSION: ctrl程序的版本号，在version.h中定义。

	memcpy( &(shared->out_buff[0]),	&FlagToDpu[0],	64*sizeof(long) );

	
	memcpy( &(shared->out_buff[POS_MA]),  &MA[0],	ma_num * sizeof(BYTE));

	memcpy( &(shared->out_buff[POS_MOD]), &MOD[0], mod_num * sizeof(WORD));
	
	memcpy( &(shared->out_buff[POS_SP]),  &SP[0],	sp_num* sizeof(float));

	memcpy( &(shared->out_buff[POS_FPA]), &FPA[0],	fpa_num* sizeof(float));

	memcpy( &(shared->out_buff[POS_FPB]), &FPB[0],	fpb_num* sizeof(float));

	for(i=0;i<loop_num;i++)
	{
		loopwarn[i] = loop[i].wCutWarn;
	}
	memcpy( &(shared->out_buff[POS_LOOPWARN]),	&loopwarn[0], loop_num * sizeof(short));

	memcpy( &(shared->out_buff[POS_PROCESS_VALUE]),	&ProcessValue[0][0], 20 * sizeof(float));

	for(i=0;i<do_num;i++)
	{
		btmp_for_send[i] = dopoint[i].dv;
	}
	memcpy( &(shared->out_buff[POS_V_DO]),	&btmp_for_send[0],	do_num * sizeof(BYTE));

	memcpy( &(shared->out_buff[POS_B_OUTPUT_DO]), &bOutputDO_by_ctrl[0], do_num * sizeof(BYTE));

	for(i=0;i<ao_num;i++)
	{
		ftmp_for_send[i] = aopoint[i].av;
	}
	memcpy( &(shared->out_buff[POS_V_AO]),	&(ftmp_for_send[0]), ao_num * sizeof(float));
	
	memcpy( &(shared->out_buff[POS_ZXQ_DAO]),	&(zxq->fdao[0]), ao_num * sizeof(float));


	for(i=0;i<di_num;i++)
	{
		btmp_for_send[i] = dipoint[i].dv;
		stmp_for_send[i] = dipoint[i].nRet;        //2018-07-13 add
	}
	memcpy( &(shared->out_buff[POS_V_DI]), &btmp_for_send[0],	di_num * sizeof(BYTE));

	memcpy( &(shared->out_buff[POS_RET_DI]), &stmp_for_send[0], di_num * sizeof(short));    //2018-07-13 add

	for(i=0;i<ai_num;i++)
	{
		ftmp_for_send[i] = aipoint[i].av;
		stmp_for_send[i] = aipoint[i].nRet;        //2017-03-30 add
	}
	memcpy( &(shared->out_buff[POS_V_AI]),	&ftmp_for_send[0],	ai_num * sizeof(float));

	memcpy( &(shared->out_buff[POS_RET_AI]), &stmp_for_send[0], ai_num * sizeof(short));    //2017-03-30 add

	memcpy( &(shared->out_buff[POS_RUN_HIGH]),	&ai_run_h[0],	ai_num* sizeof(float));
	memcpy( &(shared->out_buff[POS_RUN_LOW]),	&ai_run_l[0],	ai_num* sizeof(float));


//	printf("\n in ctrl_write_B2, -- %ld --, loop[6].wCutWarn = %d  ao[5] = %f  ----- ", 
//			FlagToDpu[1], loop[6].wCutWarn, aopoint[5].av );
	for(i=0;i<loop_num;i++)
	{
		k = loop[i].nCutWarnxh;
		if( k>=0 && k<loop_num)
		{
			if( loop_display == k )
			{
				printf("\n --------- in ctrl_write_B2, loop[%d].wCutWarn = %d ", 
						i,loop[i].wCutWarn);
				break;
			}
		}
	}
	
//	stop_time( );

	sType = TYPE_V_ZXQDD; 

	memcpy( &(shared->out_buff[POS_ZXQ_DD]),	&sType,	sizeof(short));

	memcpy( &(shared->out_buff[POS_ZXQ_DD+2]),	&(zxq->zxqdd[0]),  ao_num * sizeof(BYTE));

	return 0;
}
