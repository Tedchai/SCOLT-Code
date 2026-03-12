/**************************************  special.h ***************************/
//本程序定义DPU程序中使用的各种需要根据项目要求修改的宏
//2017-08-12 基于大庆石化热电厂的ctrl修改, 用于吉化#6炉。
#ifndef SPECIAL_H
#define SPECIAL_H
///////////////////////////////////
#define FIRST_CALL_CON_MAX	5
///////////////////////////////////
#define FALSE	0
#define TRUE    1

#define false 0
#define true  1

#define bool unsigned short

#define WORD unsigned short
#define BYTE unsigned char
#define SHORT short
#define FLOAT float
#define BOOL unsigned char
///////////////////////////////////
#define type_ai			1
#define type_ao			2
#define type_di			3
#define type_do			4

/////////////////////////
//Start 维数上限
#define ai_num_h    600
#define ao_num_h    200
#define di_num_h    800
#define do_num_h    400
//End 维数上限

#define ai_num    	600 //建立AI点表缓冲区
#define ao_num		200 //建立AO点表缓冲区
//#define ai_num		400 //建立AI点表缓冲区，
//#define ao_num		150 //建立AO点表缓冲区，
#define di_num		600 //建立DI点表缓冲区
#define do_num		300 //建立DO点表缓冲区

/////////////////////////////////////////////
//Start 维数上限
#define loop_num_h		100
#define xz_num_h		50
#define ids_num_h		50
#define pidloop_num_h	100
#define fzloop_num_h	50
//End   维数上限

#define loop_num	     40 //控制回路个数
#define xz_num			 15 //校正参数组数
#define ids_num          10 //辅助点组数
#define pidloop_num		 50 //PID 控制器个数
#define fzloop_num		 30 //Fuzzy 控制器个数


#define ma_num      120
#define mod_num     20
#define sp_num      40
#define fpa_num		30
#define fpb_num		30
//////////////////////////////////////////////////////
#define TYPE_NUM   	13

//合并define.h中部分宏定义及结构－－bxf
//#define BYTE unsigned char

/** 以下：为点表及控制组态结构体，各项目组不要修改 **/

#define xz_para_num		 30 //每组校正有30个参数
#define size_xzparaname	 24	//每个校正名字占多少字节

#define ids_para_num     20 //每组辅助点有20个
#define size_idsparaname 24 //每个辅助点注释占多少字节

#define pid_para_num	  9 //每个PID控制器有9个参数

#define fz_ex			  5 //偏差e分域维数
#define fz_ey			  7 //偏差e的微分分域维数
#define fzst_para_num	 10 //偏差e分域及其它参数，参见工程文档的FUZZY校正参数表


#define fz_state_num 	2
#define pid_state_num 	5

#define runlimit_num_max	30

//AI 点表结构体 2005-04-05
typedef struct tagAIPOINT
{
	// config data: 111 byte
	WORD    wPointID;		//	点标识
	WORD	wType;			//	点类型，2-强制设定
	short   nPacketOffset;  //  包内偏移
	short	nSPPacketOffset;//  SP包内偏移

	float	fRunLow;		//	运行下限，用于自动控制
	float	fRunHigh;		//	运行上限，用于自动控制
	float	fCutLow;		//	程控切手动下限:当av<fCutLow时，该回路切手动

	float	fCutHigh;		//	程控切手动上限:当av>fCutHigh时，该回路切手动
	float	fLimitLow;		//	量程下限:用于信号转换
	float	fLimitHigh;		//	量程上限:用于信号转换

	BYTE    StationID;		//	点所属I/O站(IDCB)的标识
	BYTE    ChannelType;	//	通道类型：0-不需；1-AI；2-DI; 3-HDI;8-来自自动
	BYTE    ChannelID;		//	点所属I/O站(IDCB)的通道标识
	BYTE    Signal;			//	信号制式0-不读，1-，2-，3-

	float	fSignalLow;		//	信号下限
	float	fSignalHigh;	//	信号上限
	BYTE	bExtract;		//	开方

	BYTE    bCorrect;		//	校正
	BYTE    bK;
	BYTE    Rate;			//	变化率限

	float	fCorrect;		//	修正量
	float   fK;				//	比例系数
	BYTE    Zuni;			//	阻尼系数—信号滤波
	BYTE    Filter;         //	小信号滤除的比例=Filter*0.01

	char	szName[16];   	//	点位号
	char	szLongName[30];	//	长名字描述
	char	szUnit[6];    	//	单位

	// realtime data: 14 byte
	float   sp_tip;			//  上传时用来装载sp;	
	float   fOriginal;		//	前端读取的物理原始值
	float	av;				//	采集到的模拟量值
	short   nRet;			//	报警值
}__attribute__((packed)) AIPOINT;

//AO 点表结构体	2005-04-05
typedef struct tagAOPOINT
{
	// config data:	80 byte	
	WORD	wPointID;	    //	点标识
	WORD	wType;		    //	点类型
	short   nPacketOffset;  //  包内偏移
	
	float	fLimitLow;	    //	量程下限
	float	fLimitHigh;	    //	量程上限

	short   nMAPacketOffset;//  MA包内偏移
	short   nGPPacketOffset;//	GP包内序号
	short   nAIID;          //  对应AIID

	BYTE    LineFlag;		//  线性标志

	BYTE    StationID0;		//	通道A的站地址
	BYTE    ChannelID0;		//	通道A的通道号
	
	BYTE    StationID1;		//	通道B的站地址
	BYTE    ChannelID1;		//	通道B的通道号

	WORD	wStartTime;     //  执行器启动所需最短时间(ms)
	BYTE    WholeTime;		//  全程时间(s)

	char	szName[16];	    //	点位号
	char	szLongName[30];	//	长文件名
	char	szUnit[6];		//	单位

	// realtime data: 12 byte
	BYTE    GP;				//  GP实时值
	BYTE    MA_tip;			//  上传时用来装载MA
	short	nRet0;			//	通道A报警值
	short   nRet1;			//	通道B报警值
	float	av;             //  模拟量实时值
	short   nRet;			//  报警值
}__attribute__((packed))AOPOINT;

//DI 点表结构体 2005-04-05
typedef struct tagDIPOINT
{
	// config data:	57 byte
	WORD	wPointID;	    //	点标识
	WORD	wType;			//	点类型:1-虚点，2-强制设定
	short   nPacketOffset;  //  包内序号

	BYTE	StationID;	    //	站地址
	BYTE    ChannelType;	//	通道类型
	BYTE	ChannelID;	    //	通道号
	BYTE    bReverse;		//  是否取反

	char	szName[16];	    //	点位号
	char	szLongName[30]; //	长名字描述

	// realtime data: 3 byte
	BYTE	dv;			    //	数字量值
	short   nRet ;          // 	报警值
}__attribute__((packed))DIPOINT;

//DO 点表结构体 2005-04-05
typedef struct tagDOPOINT
{
	// config data: 62 byte
	WORD	wPointID;		//	点标识
	WORD	wType;			//	点类型
	short   nPacketOffset;	//  包内序号
	short	nGPPacketOffset;//	GP包内序号

	short   nDIID;        
	BYTE    StationID;		//	站地址
	BYTE    ChannelID;		//	通道号
	float   fTime;			//  脉冲时间  
	char	szName[16];		//	点位号
	char	szLongName[30];	//	长名字描述
	
	// realtime data: 4 byte
	BYTE	GP;				//	GP实时值
	BYTE	dv;				//	数字量值
	short   nRet;			//	报警值
}__attribute__((packed))DOPOINT;	


//控制回路组态结构体
typedef struct tagLOOP
{
	WORD wLoopID;			//回路序号
	WORD wLoopType;			//回路类型：0—备用，1—单回路，2—双回路，3—复杂回路
	char szName[16];        //本回路名称；不用时添“备用”；

	short nao;				//阀门开度控制的输出点序号,对于复杂回路控制，该值为-1;
	short ny0;  				//内环反馈量AI测点序号；
	short nb0[2];				//作用于控制输出的前馈分量的AI采样浮点序号，若<0,则不加入该前馈；

	short ny1;  				//外环反馈量AI测点序号；
	short nb1[2];				//作用于内环给定的前馈分量的AI采样浮点序号，若<0,则不加入该前馈；

	short nfzloop[fz_state_num];		    //调用的fuzzy调节器序号，若<0，则不调用fz调节器；
	short npidloop[pid_state_num];		//调用的PID调节器序号，若<0，则不调用pid调节器；
	short nxz;                //调用的校正参数序号，若<0，则不调用；
	short nids;
	short nModxh;		    //控制模式在DCS中的序号，与nloop对应；OPU—DPU—nmodxh—nmod；
	short nAO_num;			//AO的个数　Lys 2002.2.23
	short nCutWarnxh;  		//控制回路过程值及控切手动报警序号；
	
	WORD  wMod_tip;			//(不下传)控制模式:双环系统0—外环自动，1—内环参数整定；复杂回路自定义；
	WORD  wCutWarn;			//程控切手动报警
}__attribute__((packed))LOOP;

//各控制回路的前馈系数，与控制回路序号一一相对应
typedef struct tagLOOPPARA
{
	WORD wID;
	float fb0[2];			//(回路基本可调参数)作用于内环给定的前馈分量的系数,不用时添0；
	float fb1[2];			//(回路基本可调参数)作用于控制输出的前馈分量的系数,不用时添0；
	float fDifferFw;		//阀位偏差程控切手动条件;
	float fDifferInner;		//内环偏差程控切手动条件;
	float fDifferOuter;		//外环偏差程控切手动条件;
}__attribute__((packed))LOOPPARA;

//控制回路的校正参数结构体
typedef struct tagXZ
{
	WORD wID;                    //序号
	float xz[xz_para_num];       //控制回路的校正参数数值;
	char szXzParaName[xz_para_num][size_xzparaname]; //本回路各校正参数名称;不用时添“备用”；
}__attribute__((packed))XZ;

//回路辅助点
typedef struct tagIDS
{
	WORD wID;						//辅助点组的序号
	short PointType[ids_para_num];  //辅助点的类型;
	short PointID[ids_para_num];    //辅助点的序号;
	char szNote[ids_para_num][size_idsparaname]; //参数注释
}__attribute__((packed))IDS;

//PID控制器结构体
typedef struct tagPIDLOOP
{
	WORD wID;                    //序号
	char szName[16];          //该PID控制器名称，自动与控制回路的PID组态名称一致;
	float pid[pid_para_num];  //pid参数 pid[8];
}__attribute__((packed))PIDLOOP;

//FUZZY控制器结构体
typedef struct tagFZLOOP
{
	WORD wID;                    //序号
	char  szName[16];          //该fuzzy回路名称，自动与控制回路的FUZZY组态名称一致;
	float fz[fz_ex][fz_ey];   //模糊参数 fz[5][7] 
	float fzst[fzst_para_num];    //模糊校正参数 fzst[10]      
}__attribute__((packed))FZLOOP;

//////////////////////////////////////////
typedef struct tagZXQ
{
	float e_1[ao_num_h];
	float ai_1[ao_num_h];
	
	float e_sum[ao_num_h];
	short stop_counter[ao_num_h];	

	short ret_1[ao_num_h];
	short ret_2[ao_num_h];

	short act_counter[ao_num_h];
	short act[ao_num_h];
	short act_1[ao_num_h];
	short act_2[ao_num_h];

	short zxqwarn[ao_num_h];
	
	BYTE  warn_delay[ao_num_h];

	BYTE  flag_dao[ao_num_h];
	BYTE	 zxqdd[ao_num_h];
	BYTE  open[ao_num_h];
	BYTE  shut[ao_num_h];
	
	float fdao[ao_num_h];
	float ftime[ao_num_h];
}__attribute__((packed))ZXQ;

extern ZXQ* zxq;
//////////////////////////////////////////

extern AIPOINT* aipoint;
extern AOPOINT* aopoint;
extern DIPOINT* dipoint;
extern DOPOINT* dopoint;

extern LOOP* loop;
extern LOOPPARA* looppara;
extern XZ* xz;
extern IDS* ids;
extern PIDLOOP* pidloop;
extern FZLOOP* fzloop;


///////////////////////////////////////////
//start 2005-04-17
////////////////////////////////////////////////////////////////////////////
#define AITYPE_STANDARD 0
#define AITYPE_VIRTUAL  1		//AI虚点
#define AITYPE_TEST		2       //强制设定

/////////////////////////////////////////////////////////////////////////////
#define DITYPE_STANDARD	0
#define DITYPE_VIRTUAL	1		//DI虚点
#define DITYPE_TEST		2

/////////////////////////////////////////////////////////////////////////////
#define AOTYPE_STANDARD		0	//AO单路模拟量输出
#define AOTYPE_VIRTUAL		1	//AO虚点
#define AOTYPE_PULSE		2	//AO执行器脉冲控制
#define AOTYPE_REDUNDANT	3	//AO双路冗余
#define AOTYPE_VOLTAGE		4	//AO电压型: (0-5V) (0-10V)
#define AOTYPE_VOLTAGE_TWO	5	//AO电压双路冗余

/////////////////////////////////////////////////////////////////////////////
#define DOTYPE_STANDARD		0
#define DOTYPE_VIRTUAL		1	//DO虚点
//end 


extern struct time time00;
extern struct date date00;

//---- start main_ctrl.c -------------------------
extern BYTE bOutputDO_by_ctrl[do_num];
extern BYTE MA[ma_num];

extern WORD MOD[mod_num];

extern float v_dao[ao_num];
extern float SP[sp_num];
extern float ai_run_h[ai_num];
extern float ai_run_l[ai_num];
extern float FPA[fpa_num];    //用于二次风门（速）分配系数，OPU设定后传至该数组。2008-08-30
extern float FPB[fpb_num];

extern float ProcessValue[2][10];//控制回路的过程值，[0][0-4]—主回路，[1][0-4]—从回路
extern short loop_display;      //用于显示过程值的控制回路序号，在define.c中定义

extern unsigned long nCircleDpu;
extern unsigned long nCircleCtrl;
//---- end   main_ctrl.c -------------------------

//-----start buffer.c ----------------------------
void CreateDataBuffer();
void FreeDataBuffer();
//------end buffer.c -----------------------------

//---- start shm_ctrl.c -------------------------------
extern long FlagFromDpu[64];
extern long FlagToDpu[64];
extern short loopwarn[loop_num];
extern BYTE btmp_for_send[1024];
extern float ftmp_for_send[1024];


int ReadFromShmPart1();
int WriteToShmPart2();
//---- end shm_ctrl.c ---------------------------------

extern short esc;

float min(float one,float two);
float max(float one,float two);

#endif

