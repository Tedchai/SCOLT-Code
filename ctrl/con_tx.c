/******************************** con_tx.c ****************************************************************/
/* 本程序完成具有4个氨气门的NOx回路自动控制；——复杂回路1
   外环：被控量—NOx，pid[0]，输出为内环氨气门的流量给定值；
   内环：被控量—氨流量（4个），pid[1]—pid[4]，调节量为4个氨气阀门开度。内环回路中填#1氨流量AI和氨门AO，其它在IDS中引入。
   控制模式：0—外环，NOx1—内环氨流量；
*/
#include "proj.h"
void con_tx(const short iloop,const short nao_num)
{
	static float e1_1[2],ud1_1[2],e0_1[2][4],ud0_1[2][4],fb0_1[2][2],fb1_1[2][2];
	static float fw_his[2][4][fw_his_time],ao_his[2][4][fw_his_time],sp0_his[2][4][600],nox_his[2][600],o2_his[2][600];
	static short cont1[2],cont0[2][4],cont_top[2],fw_erro_cont[2][4],y0_erro_cont[2][4],y1_erro_cont[2];
	static short cont_txfc[2],cont_txfc_1[2],cont_txfc_in[2],cont_txfc_in_1[2];
	static short nao0_1[2],zfxt_qt_1[2][2],gmj_dm_1[2][4],zfxt_start_time[2][2],zfxt_stop_time[2][2],gmj_dm_time[2][4];
	float  e1=0,de1,det_nox,du1=0,fb1,e0[4],de0[4],du0[4],alfa[4],sp0_all,fb0,aa,bb,o2_h,det_sp0;
	short  ny1,nsp1,ny0[4],nsp0[4],pid_loop[5],nao[4],nfw[4],nma[4],sd[4],cont_ao_ks[4];
	short  i,j,k,m,loop_auto,zd_num,ao_top[4],ao_top_num,Ti1,Ti0,det_sp0_ctrl;
	short  xz_xh,ids_xh,tx_xh,sp0_recover_time,gmj_num;
	short  AI_y0_all;
	short  nao_pl,nfw_pl,nma_pl;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<5;i++)pid_loop[i]=loop[iloop].npidloop[i];//0—外环暂态，1—4:内环
	if(pid_loop[0]<0)                                                       {loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//外环无控制器
	if(nao_num<1 || nao_num>4)                                              {loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//AO个数错
	for(i=0;i<nao_num;i++)                               if(pid_loop[i+1]<0){loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//内环无控制器
	nao[0]=loop[iloop].nao;                   if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO[0]点序号
	ny0[0]=loop[iloop].ny0;                   if(ny0[0]<0 || ny0[0]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI[0]点序号
	ny1=loop[iloop].ny1;                            if(ny1<0 || ny1>=ai_num){loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0[0]=aipoint[ny0[0]].nSPPacketOffset;if(nsp0[0]<0 || nsp0[0]>=sp_num){loop[iloop].wCutWarn=71;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp1=aipoint[ny1].nSPPacketOffset;            if(nsp1<0 || nsp1>=sp_num){loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	xz_xh=loop[iloop].nxz;                     if(xz_xh<0 || xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;                if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号

	tx_xh=(short)max(0.0,xz[xz_xh].xz[14]);
	tx_xh=(short)min(1.0,tx_xh);
	Ti1=(short)pidloop[pid_loop[0]].pid[1];
    Ti0=1;
	for(i=0;i<nao_num;i++)Ti0=(short)max(Ti0,pidloop[pid_loop[i+1]].pid[1]);
	sp0_recover_time=(short)min(599,Ti1);
	
	for(i=1;i<nao_num;i++){
		nao[i]=ids[ids_xh].PointID[i-1];if(type_ao!=ids[ids_xh].PointType[i-1] || nao[i]<0 || nao[i]>=ao_num){loop[iloop].wCutWarn=99+i; loop_call[iloop]=0;return;}//内环AO[1-3]点序号
		ny0[i]=ids[ids_xh].PointID[i+2];if(type_ai!=ids[ids_xh].PointType[i+2] || ny0[i]<0 || ny0[i]>=ai_num){loop[iloop].wCutWarn=102+i; loop_call[iloop]=0;return;}//内环Ai[1-3]点序号
	    nsp0[i]=aipoint[ny0[i]].nSPPacketOffset;if(nsp0[i]<0 || nsp0[i]>=sp_num)                             {loop[iloop].wCutWarn=102+i; loop_call[iloop]=0;return;}//内环设定值数组序号
	}
	AI_y0_all=ids[ids_xh].PointID[6];if(type_ai!=ids[ids_xh].PointType[6] || AI_y0_all<0 || AI_y0_all>=ai_num){loop[iloop].wCutWarn=106; loop_call[iloop]=0;return;}

	//一个反应器，用主副氨阀控制，主氨阀投自动，副氨阀退出自动;
    nao_pl=-1;nfw_pl=-1;nma_pl=-1;
	j=ids[ids_xh].PointID[0]; k=ids[ids_xh].PointID[3];
	if(type_ao==ids[ids_xh].PointType[1] && j>=0 && j<ao_num && k<0 && 1==nao_num)nao_pl=j;
	if(nao_pl>=0){
		nfw_pl=aopoint[nao_pl].nAIID;           if(nfw_pl<0 || nfw_pl>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma_pl=aopoint[nao_pl].nMAPacketOffset; if(nma_pl<0 || nma_pl>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma_pl]=manu_flag;//本控制回路初次调用，切手动并初始化
	    if(pid_loop[2]<0)                                                     {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//内环无控制器
	}

	for(i=0;i<nao_num;i++){
		nsp0[i]=aipoint[ny0[i]].nSPPacketOffset;if(nsp0[i]<0 || nsp0[i]>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号//cq:重复了吧
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		
		//一个反应器，用主副氨阀控制，主氨阀投自动，副氨阀退出自动;
		if(nma_pl>=0){
			if(1==MA[nma[0]])MA[nma_pl]=0;
			if(1==MA[nma_pl]){nao[0]=nao_pl;nfw[0]=nfw_pl;nma[0]=nma_pl;pid_loop[1]=pid_loop[2];}
		}
		
		sd[i]=MA[nma[i]];
		if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，  AO跟踪阀位
		else                 zxq->fdao[nao[i]]=0.0;                //执行器非点动，脉冲输出清零 


		if(aipoint[nfw[i]].nRet!=0)   fw_erro_cont[tx_xh][i]++;
		else                          fw_erro_cont[tx_xh][i]=0;
		if(fw_erro_cont[tx_xh][i]>100)fw_erro_cont[tx_xh][i]=100;
	}

	if(cont1[tx_xh]>0)cont1[tx_xh]--;
	for(i=0;i<nao_num;i++)if(cont0[tx_xh][i]>0)cont0[tx_xh][i]--;
	if(cont_txfc[tx_xh]>0)cont_txfc[tx_xh]--;
	if(cont_txfc[tx_xh]<0)cont_txfc[tx_xh]++;
	if(cont_txfc_in[tx_xh]>0)cont_txfc_in[tx_xh]--;
	if(cont_txfc_in[tx_xh]<0)cont_txfc_in[tx_xh]++;
	if(aipoint[ny1].nRet!=0)   y1_erro_cont[tx_xh]++;
	else                       y1_erro_cont[tx_xh]=0;
	if(y1_erro_cont[tx_xh]>100)y1_erro_cont[tx_xh]=100;
	

	for(i=0;i<nao_num;i++){
		if(aipoint[ny0[i]].nRet!=0)   y0_erro_cont[tx_xh][i]++;
	    else                          y0_erro_cont[tx_xh][i]=0;
	    if(y0_erro_cont[tx_xh][i]>100)y0_erro_cont[tx_xh][i]=100;
	}
	
	//脱硫塔出口NOX反吹DI信号
	j=ids[ids_xh].PointID[7];
	if(type_di==ids[ids_xh].PointType[7] && j>=0 && j<di_num){
		if((short)xz[xz_xh].xz[1]==dipoint[j].dv && 0==dipoint[j].nRet){
			cont_txfc[tx_xh]=(short)max(cont_txfc[tx_xh],xz[xz_xh].xz[0]);
		}
	}
	
	//脱硝塔出口NOX反吹DI信号
	j=ids[ids_xh].PointID[8];
	if(type_di==ids[ids_xh].PointType[8] && j>=0 && j<di_num){
		if((short)xz[xz_xh].xz[2]==dipoint[j].dv && 0==dipoint[j].nRet){
			cont_txfc[tx_xh]=(short)max(cont_txfc[tx_xh],xz[xz_xh].xz[0]);
		}
	}
	else{
		//氧量越限，判断为脱硝反吹
	    j=ids[ids_xh].PointID[16];
	    if(type_ai==ids[ids_xh].PointType[16] && j>=0 && j<ai_num){
			o2_his[tx_xh][0]=aipoint[j].av;
		    o2_h=aipoint[j].fRunHigh;
		    if(o2_his[tx_xh][0]>o2_h && 0==aipoint[j].nRet)cont_txfc[tx_xh]=(short)max(cont_txfc[tx_xh],xz[xz_xh].xz[0]);
	    }
	    else{o2_his[tx_xh][0]=0.0; o2_h=20.0;}
	}

	//脱硝塔入口NOX反吹DI信号
	j=ids[ids_xh].PointID[15];
	if(type_di==ids[ids_xh].PointType[15] && j>=0 && j<di_num){
		if((short)xz[xz_xh].xz[4]==dipoint[j].dv && 0==dipoint[j].nRet)cont_txfc_in[tx_xh]=(short)max(cont_txfc_in[tx_xh],xz[xz_xh].xz[0]);
	}

	//计算内环输出补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
	        if(fabs(fb0_1[tx_xh][i])<0.0001 && fabs(aipoint[j].av)>0.001)fb0_1[tx_xh][i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[tx_xh][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb0=fb0+aa*looppara[iloop].fb0[i];
			fb0_1[tx_xh][i]=aipoint[j].av;
		}
        else fb0_1[tx_xh][i]=0.0;
	}
	
	//计算外环输出补偿:0——入口NOX，1——其它
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
		    if(fabs(fb1_1[tx_xh][i])<0.0001 && fabs(aipoint[j].av)>0.001)fb1_1[tx_xh][i]=aipoint[j].av;//初次加入前馈，无扰
			if(cont_txfc_in[tx_xh]>0 && 0==i)fb1_1[tx_xh][i]=aipoint[j].av;//脱硝反吹，取消入口NOX补偿，2019-6-30，仪征
			aa=aipoint[j].av-fb1_1[tx_xh][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.05 && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[tx_xh][i]=aipoint[j].av;
		}
        else fb1_1[tx_xh][i]=0.0;
	}
    if(Ti1>10000)fb1=0.0;//外环参数整定

	gmj_num=(short)max(0,xz[xz_xh].xz[15]); gmj_num=(short)min(gmj_num,4); //制粉系统或CFB的给煤机个数

	//制粉系统启>0、停<0，补偿氨流量给定值
    det_sp0=0.0;
	j=ids[ids_xh].PointID[10];
	if(type_ai==ids[ids_xh].PointType[10] && j>=0 && (j+2)<ai_num){
		k=(short)min(2,gmj_num);
		for(i=0;i<k;i++){
            //启制粉SP0脉冲控制
			if((short)aipoint[i+j].av>0 && 0==zfxt_qt_1[tx_xh][i]){
				det_sp0=det_sp0+xz[xz_xh].xz[8];
				zfxt_start_time[tx_xh][i]=(short)aipoint[i+j].av;
			}
			m=(short)max(1.0,(zfxt_start_time[tx_xh][i]-xz[xz_xh].xz[7]));
			if((short)aipoint[i+j].av<m && zfxt_qt_1[tx_xh][i]>=m)det_sp0=det_sp0-xz[xz_xh].xz[8];
            
			//停制粉SP0脉冲控制
			if((short)aipoint[i+j].av<-2900 && 0==zfxt_qt_1[tx_xh][i]){//2019-05-20，躲开间歇抽粉时，aipoint[i+j].av值重复变负
				det_sp0=det_sp0+xz[xz_xh].xz[9];
				zfxt_stop_time[tx_xh][i]=(short)aipoint[i+j].av;
			}
			m=(short)min(-1,(zfxt_stop_time[tx_xh][i]+xz[xz_xh].xz[7]));
			if((short)aipoint[i+j].av>=m && zfxt_qt_1[tx_xh][i]<m)det_sp0=det_sp0-xz[xz_xh].xz[9];
			
			zfxt_qt_1[tx_xh][i]=(short)aipoint[i+j].av;
		}
		for(i=k;i<2;i++)zfxt_qt_1[tx_xh][i]=0;
	}
	else{
		for(i=0;i<2;i++){zfxt_qt_1[tx_xh][i]=0;zfxt_start_time[tx_xh][i]=0;zfxt_stop_time[tx_xh][i]=0;}
	}
	

	//断煤SP0脉冲控制
	j=ids[ids_xh].PointID[11];
	if(type_ai==ids[ids_xh].PointType[11] && j>=0 && (j+4)<ai_num){
		for(i=0;i<gmj_num;i++){
			if((short)aipoint[i+j].av>0  && 0==gmj_dm_1[tx_xh][i]){
				det_sp0=det_sp0+xz[xz_xh].xz[10];
			    gmj_dm_time[tx_xh][i]=(short)aipoint[i+j].av;
			}
			m=(short)max(1.0,(gmj_dm_time[tx_xh][i]-xz[xz_xh].xz[7]));
			if((short)aipoint[i+j].av<m && gmj_dm_1[tx_xh][i]>=m)det_sp0=det_sp0-xz[xz_xh].xz[10];
			gmj_dm_1[tx_xh][i]=(short)aipoint[i+j].av;
		}
		for(i=gmj_num;i<4;i++)gmj_dm_1[tx_xh][i]=0;
	}
	else{ 
		for(i=0;i<4;i++){gmj_dm_1[tx_xh][i]=0;gmj_dm_time[tx_xh][i]=0;}
	}
    
	//脉冲控制标志
	det_sp0_ctrl=0;
	for(i=0;i<2;i++) if(zfxt_qt_1[tx_xh][i]!=0)det_sp0_ctrl++;
	for(i=0;i<4;i++) if(gmj_dm_1[tx_xh][i]>0)  det_sp0_ctrl++;

	
	//计算外、内环偏差
	e1=SP[nsp1]-aipoint[ny1].av;
	for(i=0;i<nao_num;i++)e0[i]=SP[nsp0[i]]-aipoint[ny0[i]].av;

	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(j=0;j<600;j++){
			for(i=0;i<nao_num;i++)sp0_his[tx_xh][i][j]=SP[nsp0[i]];
			nox_his[tx_xh][j]=aipoint[ny1].av;
			o2_his[tx_xh][j]=o2_his[tx_xh][0];	
		}

		e1_1[tx_xh]=e1;
		ud1_1[tx_xh]=0.0;
		cont1[tx_xh]=1;
		for(i=0;i<nao_num;i++){
			SP[nsp0[i]]=aipoint[ny0[i]].av;
			zxq->fdao[nao[i]]=0.0;
		    e0_1[tx_xh][i]=e0[i];
		    ud0_1[tx_xh][i]=0.0;
		    cont0[tx_xh][i]=1;
			fw_erro_cont[tx_xh][i]=0;
			y0_erro_cont[tx_xh][i]=0;
			for(j=0;j<fw_his_time;j++){
				fw_his[tx_xh][i][j]=aipoint[nfw[i]].av;
				ao_his[tx_xh][i][j]=aopoint[nao[i]].av;
			}
		}
		 y1_erro_cont[tx_xh]=0;
        cont_txfc[tx_xh]=0;
		cont_txfc_1[tx_xh]=0;
		cont_txfc_in[tx_xh]=0;
		cont_txfc_in_1[tx_xh]=0;
		cont_top[tx_xh]=0;
		nao0_1[tx_xh]=nao[0];
		for(i=0;i<2;i++){zfxt_qt_1[tx_xh][i]=0; zfxt_start_time[tx_xh][i]=0; zfxt_stop_time[tx_xh][i]=0;}
		for(i=0;i<4;i++){gmj_dm_1[tx_xh][i]=0;  gmj_dm_time[tx_xh][i]=0;}
		return;
	}

	if(nao0_1[tx_xh]!=nao[0]){
		for(j=0;j<fw_his_time;j++){
			fw_his[tx_xh][0][j]=aipoint[nfw[0]].av;
			ao_his[tx_xh][0][j]=aopoint[nao[0]].av;
		}
	}

	e1=SP[nsp1]-aipoint[ny1].av;

    aa=-10000.0;bb=10000.0;
	for(i=0;i<30;i++){
		aa=max(aa,nox_his[tx_xh][i]);
		bb=min(bb,nox_his[tx_xh][i]);
	}
	det_nox=aa-bb;
	
	//氧量恢复，脱硝反吹延时停止
	k=0;j=0;
	for(i=60;i<120;i++)	if(o2_his[tx_xh][i]>o2_h)k++;//前60秒越限计时
	for(i=0; i<60; i++)	if(o2_his[tx_xh][i]<o2_h)j++;//后60秒恢复计时
	if(60==k && 60==j)cont_txfc[tx_xh]=0;

	//计算回路手自动
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(sd[i]==auto_flag){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;
			j=1;
			if(!zxq->zxqdd[nao[i]]){//执行器非点动控制
				if(fw_erro_cont[tx_xh][i]>10){//阀位信号AI通信连续10次返回值≠0
					sd[i]=manu_flag;
				    loop[iloop].wCutWarn=20;
					j=0;
				}
				else if(fabs(fw_his[tx_xh][i][0]-fw_his[tx_xh][i][2])>looppara[iloop].fDifferFw){//阀位信号突变
					sd[i]=manu_flag;
				    loop[iloop].wCutWarn=21;
					j=0;
				}
			}
			
			if(y0_erro_cont[tx_xh][i]>10 || -56==aipoint[ny0[i]].nRet){//内环y0故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			else if(fabs(e0[i])>looppara[iloop].fDifferInner){     //内环e0越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=31;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			if(y1_erro_cont[tx_xh]>10 || -56==aipoint[ny1].nRet){//外环y1故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=40;
			    if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}

			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
		if(sd[i]==auto_flag)zd_num++;
	}
    if(zd_num)loop_auto=auto_flag;
	else      loop_auto=manu_flag;

	//计算流量分配系数
	for(i=0;i<4;i++)alfa[i]=0.0;
	aa=0.0;
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i])aa=aa+aipoint[ny0[i]].fRunHigh;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			if(aa>0.1)alfa[i]=aipoint[ny0[i]].fRunHigh/aa;
			else      alfa[i]=1.0/zd_num;
		}
	}

    //氨门到限计算
	ao_top_num=0;aa=0.0;k=0;
	for(i=0;i<nao_num;i++){
		ao_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].fRunHigh-0.5))ao_top[i]= 1;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].fRunLow +0.5))ao_top[i]=-1;
		}
		aa=aa+aopoint[nao[i]].av;
		if(ao_top[i]>0){ao_top_num++;k++;}
		if(ao_top[i]<0){ao_top_num--;k++;}
	}
	if(k>0 && ao_top_num!=k && ao_top_num!=-k){
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i])aopoint[nao[i]].av=aa/(float)k;
			ao_his[tx_xh][i][0]=aopoint[nao[i]].av;
		}
	}
	
	//自动模拟实验，AO到限，改变SP值，重复运行
	aa=min(5.0,0.5*looppara[iloop].fDifferOuter);
	if(auto_test>=1 &&  ao_top_num== zd_num && zd_num>0 && cont_top[tx_xh]>5*Ti0){SP[nsp1]=aipoint[ny1].av+aa;e1= aa;e1_1[tx_xh]= aa;}
	if(auto_test>=1 &&  ao_top_num==-zd_num && zd_num>0 && cont_top[tx_xh]>5*Ti0){SP[nsp1]=aipoint[ny1].av-aa;e1=-aa;e1_1[tx_xh]=-aa;}
	
	//计算总流量上限、总流量给定sp0_all
	aa=0.0;sp0_all=0.0;
	for(i=0;i<nao_num;i++){
		aa=aa+ai_run_h[ny0[i]];
		sp0_all=sp0_all+SP[nsp0[i]];
	}
	ai_run_h[AI_y0_all]=aa;
    j=aipoint[AI_y0_all].nSPPacketOffset;//用于OPU显示
	if(j>=0 && j<sp_num)SP[j]=sp0_all;

	//自动控制循环体    
	de1=e1-e1_1[tx_xh];
	if(auto_flag==loop_auto){//外环自动
		du1=0.0;
		if(!cont1[tx_xh]){
			cont1[tx_xh]=(short)max(1.0,pidloop[pid_loop[0]].pid[4]);
			du1=pid(pidloop[pid_loop[0]].pid[0],pidloop[pid_loop[0]].pid[1],
			        pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
			        pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
			        pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
			        pidloop[pid_loop[0]].pid[8],&e1, &e1_1[tx_xh], &ud1_1[tx_xh]);
		}

		//反吹期间停止调节,加氨前馈加强
		if(cont_txfc[tx_xh]!=0){
			du1=0.0;                 
			if(fb1>0.0)fb1=max(1.0,xz[xz_xh].xz[3])*fb1;
		}

		du1=du1+fb1+det_sp0;
	
		//AO到限，限制外环输出
		if(ao_top_num== zd_num && du1>0.0)du1=0.0;
        if(ao_top_num==-zd_num && du1<0.0)du1=0.0;


	    j=ids[ids_xh].PointID[9];//氨逃逸大，不加氨 
		if(type_ai==ids[ids_xh].PointType[9] && j>=0 && j<ai_num){
			if(aipoint[j].av>=aipoint[j].fRunHigh)du1=min(0.0,du1);
		}
	
		j=ids[ids_xh].PointID[17];//热解炉出口温度低，氨不增
		if(type_ai==ids[ids_xh].PointType[17] && j>=0 && j<ai_num){
			if(aipoint[j].av<aipoint[j].fRunLow && du1>0.0)du1=0.0;
		}
		j=ids[ids_xh].PointID[18];//反应器入口温度低，氨不增 
		if(type_ai==ids[ids_xh].PointType[18] && j>=0 && j<ai_num){
			if(aipoint[j].av<aipoint[j].fRunLow && du1>0.0)du1=0.0;
		}
		
		
		//AO到限计时
		if(auto_test>=1)aa=0.01;
		else            aa=10.0;
		bb=nox_his[tx_xh][0]-nox_his[tx_xh][10];
		if(ao_top_num == zd_num){//氨门全开
			if(     e1<-aa)                 cont_top[tx_xh]++;//NOX高  ，计时
			else if(e1<-(aa/2.0) && bb>-0.1)cont_top[tx_xh]++;//NOX略高，但下降慢，计时
			else                            cont_top[tx_xh]=0;
			if(bb<-5.0)                     cont_top[tx_xh]=0;//NOX下降快，解除SP0跟踪
		}
		else if(ao_top_num==-zd_num){//氨门全关
			if(     e1>aa)                 cont_top[tx_xh]++;//NOX低  ，计时
			else if(e1>(aa/2.0) && bb< 0.1)cont_top[tx_xh]++;//NOX略低，但上升慢，计时
			else                           cont_top[tx_xh]=0;
			if(bb>5.0)                     cont_top[tx_xh]=0;//NOX上升快，解除SP0跟踪
		}
		else                               cont_top[tx_xh]=0;//氨门可调
		if(cont_top[tx_xh]>10*Ti0)         cont_top[tx_xh]=10*Ti0;
	

        //计算内环给定值		
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				if(zd_num>=2 && zd_num<nao_num && du1<0.0 && aopoint[nao[i]].av<xz[xz_xh].xz[5])alfa[i]=0.0;//限制氨阀开度不平衡
				SP[nsp0[i]]=SP[nsp0[i]]+alfa[i]*du1;
				
				//反吹时刻，若没有发生脉冲控制，则sp0取前一个周期均值，防止NOX变化过大，2019-04-01安庆
				if(0==det_sp0_ctrl && ((0==cont_txfc_1[tx_xh] && cont_txfc[tx_xh]!=0) || (0==cont_txfc_in_1[tx_xh] && cont_txfc_in[tx_xh]!=0))){
					aa=0.0;
					sp0_his[tx_xh][i][0]=SP[nsp0[i]];
					for(j=0;j<sp0_recover_time;j++)aa=aa+sp0_his[tx_xh][i][j];
					SP[nsp0[i]]=aa/(float)sp0_recover_time;
				}

				//AO长时间到限：内环跟踪;
				if(cont_top[tx_xh]>=3*Ti0){SP[nsp0[i]]=aipoint[ny0[i]].av;e0_1[tx_xh][i]=0.0;}

				if(SP[nsp0[i]]>aipoint[ny0[i]].fRunHigh)SP[nsp0[i]]=aipoint[ny0[i]].fRunHigh;
		        if(SP[nsp0[i]]<aipoint[ny0[i]].fRunLow) SP[nsp0[i]]=aipoint[ny0[i]].fRunLow;
			}
		}
	}
	else{//外环手动
//		SP[nsp1]=aipoint[ny1].av;
		e1_1[tx_xh]=e1;
		du1=0.0;
		ud1_1[tx_xh]=0.0;
		cont1[tx_xh]=0;
		cont_top[tx_xh]=0;
		for(i=0;i<2;i++){zfxt_qt_1[tx_xh][i]=0; zfxt_start_time[tx_xh][i]=0; zfxt_stop_time[tx_xh][i]=0;}
		for(i=0;i<4;i++){gmj_dm_1[tx_xh][i]=0;  gmj_dm_time[tx_xh][i]=0;}
	}

	//内环控制
    for(i=0;i<nao_num;i++){
		e0[i]=SP[nsp0[i]]-aipoint[ny0[i]].av;
	    de0[i]=e0[i]-e0_1[tx_xh][i];
		du0[i]=0.0;
		if(auto_flag==sd[i]){
			if(!cont0[tx_xh][i]){
				j=i+1;
				cont0[tx_xh][i]=(short)max(1,pidloop[pid_loop[j]].pid[4]);
				aa=max(0.0,xz[xz_xh].xz[5]);aa=min(90.0,aa);//截门特性区
				bb=max(0.1,xz[xz_xh].xz[6]);bb=min(1.0,bb); //Kp修正
				if(aopoint[nao[i]].av>aa)bb=1.0;
				bb=bb*pidloop[pid_loop[j]].pid[0];
			    du0[i]=pid(bb                         ,pidloop[pid_loop[j]].pid[1],
			               pidloop[pid_loop[j]].pid[2],pidloop[pid_loop[j]].pid[3],
			               pidloop[pid_loop[j]].pid[4],pidloop[pid_loop[j]].pid[5],
				           pidloop[pid_loop[j]].pid[6],pidloop[pid_loop[j]].pid[7],
				           pidloop[pid_loop[j]].pid[8],&e0[i], &e0_1[tx_xh][i], &ud0_1[tx_xh][i]);
			}
			du0[i]=du0[i]+fb0;
		}
		else{//内环手动
			SP[nsp0[i]]=aipoint[ny0[i]].av;
			e0_1[tx_xh][i]=e0[i];
		    ud0_1[tx_xh][i]=0.0;
		    cont0[tx_xh][i]=0;
		}
	}

	//计算AO输出、限幅及保护
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && 0==first_call_con_1){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].av+0.7*looppara[iloop].fDifferFw) && du0[i]>0.0)du0[i]=0.0;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].av-0.7*looppara[iloop].fDifferFw) && du0[i]<0.0)du0[i]=0.0;
			
			aopoint[nao[i]].av=aopoint[nao[i]].av+du0[i];
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].fRunLow);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].fRunHigh);

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du0[i];
//			    if(aipoint[nfw[i]].av<aipoint[nfw[i]].fRunLow   && zxq->fdao[nao[i]]<-0.000001)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>aipoint[nfw[i]].fRunHigh  && zxq->fdao[nao[i]]> 0.000001)zxq->fdao[nao[i]]=0.0;
			}
		}
		
		//AO保护：AO算错、卡塞切手动
		cont_ao_ks[i]=0;
		if(auto_flag==sd[i] && 0==first_call_con_1){
			//计算阀门卡塞:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
			k=(short)min(61.0,fw_his_time-1);
			for(j=0;j<k;j++){
				if((ao_his[tx_xh][i][j]-fw_his[tx_xh][i][j])> 5.0 && fabs(fw_his[tx_xh][i][j]-fw_his[tx_xh][i][k])<1.5)cont_ao_ks[i]++; //开卡塞计时
			    if((ao_his[tx_xh][i][j]-fw_his[tx_xh][i][j])<-5.0 && fabs(fw_his[tx_xh][i][j]-fw_his[tx_xh][i][k])<1.5)cont_ao_ks[i]--; //关卡塞计时
		    }
			
			if(k==cont_ao_ks[i] || -k==cont_ao_ks[i]){//阀门卡塞，切手动，AO跟踪阀位
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=25;
				aopoint[nao[i]].av=aipoint[nfw[i]].av;
			}
			else if(fabs(aopoint[nao[i]].av-ao_his[tx_xh][i][0])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=26;
				aopoint[nao[i]].av=ao_his[tx_xh][i][0];
			}
		}
		MA[nma[i]]=sd[i];
	}

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		for(i=0;i<2;i++){
			for(j=0;j<10;j++)ProcessValue[i][j]=0;
		}

		ProcessValue[1][0]=e1;
	    ProcessValue[1][1]=det_nox;
		ProcessValue[1][2]=det_sp0;
		ProcessValue[1][3]=du1;
		ProcessValue[1][4]=cont1[tx_xh];
		ProcessValue[1][5]=ao_top_num;
		ProcessValue[1][6]=cont_top[tx_xh];
		ProcessValue[1][7]=cont_txfc[tx_xh]+cont_txfc_in[tx_xh];
		for(i=0;i<4;i++)ProcessValue[1][8]=ProcessValue[1][8]+gmj_dm_1[tx_xh][i];
		ProcessValue[1][9]=fb1;

		j=(short)xz[xz_xh].xz[29]-1;
		if(j<0 || j>=nao_num)j=0;
		
		ProcessValue[0][0]=e0[j];
		ProcessValue[0][1]=de0[j];
		ProcessValue[0][2]=zd_num;
		ProcessValue[0][3]=du0[j];
		ProcessValue[0][4]=cont0[tx_xh][j];
		ProcessValue[0][5]=aopoint[nao[j]].av;
		ProcessValue[0][6]=SP[nsp0[j]];
		ProcessValue[0][7]=sp0_all;
		for(i=0;i<2;i++)ProcessValue[0][8]=ProcessValue[0][8]+zfxt_qt_1[tx_xh][i];
		ProcessValue[0][9]=fb0;
		
		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[0][i]=sp0_his[tx_xh][i][0];
			}
		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++)ProcessValue[0][i]=0;
			for(i=0;i<2;i++){ProcessValue[0][i]=zfxt_qt_1[tx_xh][i]; ProcessValue[1][i]=zfxt_start_time[tx_xh][i];}
			for(i=0;i<4;i++){ProcessValue[0][2+i]=gmj_dm_1[tx_xh][i];ProcessValue[1][2+i]=gmj_dm_time[tx_xh][i];}
            ProcessValue[1][7]=zfxt_stop_time[tx_xh][0];
            ProcessValue[1][8]=zfxt_stop_time[tx_xh][1];
            ProcessValue[0][6]=gmj_num;
            ProcessValue[0][9]=det_sp0;
            ProcessValue[1][9]=det_sp0_ctrl;
		}

		k=(short)xz[xz_xh].xz[29]-11;
		if(k>=0 && k<nao_num){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nox_his[tx_xh][10*i];
			    ProcessValue[0][i]=sp0_his[tx_xh][k][10*i];
			}
			ProcessValue[1][9]=nox_his[tx_xh][599];
			ProcessValue[0][9]=sp0_his[tx_xh][k][599];
		}
		if(22==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
		        ProcessValue[1][i]=cont_ao_ks[i];
		        ProcessValue[0][i]=ao_top[i];
			}
		}
		k=(short)xz[xz_xh].xz[29]-30;
		if(k>=0 && k<4){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=ao_his[tx_xh][k][10*i];
		        ProcessValue[0][i]=fw_his[tx_xh][k][10*i];
			}
		}
		if(40==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nox_his[tx_xh][10*i];
				ProcessValue[0][i]=o2_his[tx_xh][10*i];
			}
		}
	    if(41==(short)xz[xz_xh].xz[29])ProcessValue[1][1]=de1;
	}

	cont_txfc_1[tx_xh]=cont_txfc[tx_xh];
	cont_txfc_in_1[tx_xh]=cont_txfc_in[tx_xh];

    //存储历史数据
	for(j=599;j>0;j--){
		for(i=0;i<nao_num;i++)sp0_his[tx_xh][i][j]=sp0_his[tx_xh][i][j-1];		
	    nox_his[tx_xh][j]=nox_his[tx_xh][j-1];
        o2_his[tx_xh][j]=o2_his[tx_xh][j-1];	
	}
	for(i=0;i<nao_num;i++)sp0_his[tx_xh][i][0]=SP[nsp0[i]];
	nox_his[tx_xh][0]=aipoint[ny1].av;
	
	for(i=0;i<nao_num;i++){
		for(j=fw_his_time-1;j>0;j--){
			fw_his[tx_xh][i][j]=fw_his[tx_xh][i][j-1];
			ao_his[tx_xh][i][j]=ao_his[tx_xh][i][j-1];
		}
		fw_his[tx_xh][i][0]=aipoint[nfw[i]].av;
		ao_his[tx_xh][i][0]=aopoint[nao[i]].av;
	}
	
	nao0_1[tx_xh]=nao[0];
	
	//记录本控制回路是否工作
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
