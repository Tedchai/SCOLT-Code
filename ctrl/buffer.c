/*********************************************************/
#include "proj.h"

AIPOINT *aipoint;
AOPOINT *aopoint;
DIPOINT *dipoint;
DOPOINT *dopoint;

LOOP* loop;
LOOPPARA* looppara;
XZ* xz;
IDS* ids;
PIDLOOP* pidloop;
FZLOOP* fzloop;

ZXQ* zxq;


void CreateDataBuffer(void)
{

    //Setting all pointers to NULL before all malloc function is very important,
    //because in the FreeDateBuffer() a pointer being NULL or not is
    //very important for run or not run free fuction.
    aipoint 	= NULL;
    aopoint 	= NULL;
    dipoint 	= NULL;
    dopoint 	= NULL;

    aipoint=malloc(ai_num*sizeof(AIPOINT));
    if(NULL==aipoint)
        goto errreport;
    memset(aipoint,0x00,ai_num*sizeof(AIPOINT));


    aopoint=malloc(ao_num*sizeof(AOPOINT));
    if(NULL==aopoint)
        goto errreport;
    memset(aopoint,0x00,ao_num*sizeof(AOPOINT));


    dipoint=malloc(di_num*sizeof(DIPOINT));
    if(NULL==dipoint)
        goto errreport;
    memset(dipoint,0x00,di_num*sizeof(DIPOINT));


    dopoint=malloc(do_num*sizeof(DOPOINT));
    if(NULL==dopoint)
        goto errreport;
    memset(dopoint,0x00,do_num*sizeof(DOPOINT));

	loop=NULL;
    loop=malloc(loop_num * sizeof(LOOP));
    if(NULL==loop)
        goto errreport;

    looppara=NULL;
    looppara=malloc(loop_num * sizeof(LOOPPARA));
    if(NULL==looppara)
        goto errreport;

    xz=NULL;
    xz=malloc(xz_num * sizeof(XZ));
    if(NULL==xz)
        goto errreport;

    ids=NULL;
    ids=malloc(ids_num * sizeof(IDS));
    if(NULL==ids)
        goto errreport;

    pidloop=NULL;
    pidloop=malloc(pidloop_num * sizeof(PIDLOOP));
    if(NULL==pidloop)
        goto errreport;

    fzloop=NULL;
    fzloop=malloc(fzloop_num * sizeof(FZLOOP));
    if(NULL==fzloop)
        goto errreport;

	zxq=NULL;
    zxq=malloc(sizeof(ZXQ));
    if(NULL==zxq)
        goto errreport;

    return;

errreport:
    FreeDataBuffer();
    printf("No enough memory space! Program abort!\n");
 
    exit(-1);
}

/*********************************************************/
void FreeDataBuffer(void)
{
    printf("\nfree ");

    if(zxq!=NULL)
    {
        free(zxq);
    }


    if(fzloop!=NULL)
    {
        free(fzloop);
    }

    if(pidloop!=NULL)
    {
        free(pidloop);
    }

    if(ids!=NULL)
    {
        free(ids);
    }

    if(xz!=NULL)
    {
        free(xz);
    }

    if(looppara!=NULL)
    {
        free(looppara);
    }

    if(loop!=NULL)
    {
        free(loop);
    }

    if(dopoint!= NULL)
    {
        free(dopoint);
    }

    if(dipoint!= NULL)
    {
        free(dipoint);
    }

	if(aopoint!= NULL)
    {
        free(aopoint);
    }
    
    if(aipoint!= NULL)
    {
        free(aipoint);
    }

	printf(" finished. ");
    return;
}

