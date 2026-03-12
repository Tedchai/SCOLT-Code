/******************************** loop2.c **********************************/
/* 本程序完成双闭环回路的自动控制，调用序号iloop为回路组态的顺序号；
   变量iloop为控制回路被DPU调用的顺序号，该值为0——loop_num-1,若为负数，则该回路为备用状态；
   本单回路具有nao_num=1个执行器AO
   pid_loop[0、2、3、4]—内环；pid_loop[1]—外环；
   AO量程分区， 0-xz[0]；xz[0-1]；xz[1-2]；xz[2-3]；
                  pid0,    pid2,    pid3,    pid4 
*/
#include "proj.h"
void loop2(const short iloop,const short nao_num)
{
	static float e1_1[loop2_num],ud1_1[loop2_num],sp1_1[loop2_num],fb1_1[loop2_num][2];
	static float e0_1[loop2_num],ud0_1[loop2_num],y0_1[loop2_num] ,fb0_1[loop2_num][2];
	static float fw_his[loop2_num][fw_his_time],fw_aver_his[loop2_num][fw_his_time],ao_his[loop2_num][fw_his_time];
	static short ifb0_1[loop2_num][2],ifb0_ret_1[loop2_num][2],cont_fb0_delay[loop2_num][2];
	static short ifb1_1[loop2_num][2],ifb1_ret_1[loop2_num][2],cont_fb1_delay[loop2_num][2];
    static short cont1[loop2_num],cont0[loop2_num],cont_zn[loop2_num],cont_zt[loop2_num];
    static short cont_top[loop2_num],sd_1[loop2_num],fw_erro_cont[loop2_num],y0_erro_cont[loop2_num],y1_erro_cont[loop2_num];
	static short cont_jws_sc1[loop2_num],cont_jws_sc2[loop2_num];
	float  e1,de1,du1,fb1;
	float  e0,de0,du0,fb0,aa,bb,zn_xs,jws_fh_i,kp0,det_fw_max,ao_lc;
	short  nao,ny0,ny1,pid_loop[10],fz_loop[2],display0,display1,controler0,top_time,fw_cycle;
	short  i,j,k,sd,ao_top,fw_hgh_cs,fw_low_cs,cont_ao_ks,pid_test,aoks_time;
	short  nsp0,nsp1,nma,nfw,modxh,xz_xh,jws_fhjs;//ids_xh,

	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	if(iloop>(loop2_num-1))          {loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;} //loop2组态序号超过10
	for(i=0;i<2;i++)fz_loop[i] =-1;
	for(i=0;i<10;i++)pid_loop[i]=-1;

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<fz_state_num; i++)fz_loop[i]=loop[iloop].nfzloop[i];
	for(i=0;i<pid_state_num;i++)pid_loop[i]=loop[iloop].npidloop[i];

	if(pid_loop[0]<0 && fz_loop[0]<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无控制器
	if(pid_loop[1]<0 && fz_loop[1]<0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//外环无控制器
	if(nao_num!=1)                   {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数非1

	if(pid_loop[2]<0)pid_loop[2]=pid_loop[0];
	for(i=3;i<10;i++) if(pid_loop[i]<0)pid_loop[i]=pid_loop[i-1];
	
	nao=loop[iloop].nao;    if(nao<0 || (nao+nao_num-1)>=ao_num)   {loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO点序号
	ao_lc=0.01*(aopoint[nao].fLimitHigh-aopoint[nao].fLimitLow);if(ao_lc<0.001){loop[iloop].wCutWarn=420;loop_call[iloop]=0;return;}
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)   {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;              if(ny1<0   || ny1>=ai_num)   {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset;if(nsp0<0  || nsp0>=sp_num)  {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp1=aipoint[ny1].nSPPacketOffset;if(nsp1<0  || nsp1>=sp_num)  {loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	modxh=loop[iloop].nModxh;         if(modxh<0 || modxh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz; 
//	ids_xh=loop[iloop].nids;  
	nfw=aopoint[nao].nAIID;           if(nfw<0 || nfw>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
	nma=aopoint[nao].nMAPacketOffset; if(nma<0 || nma>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
	if(0==loop_call_1[iloop])MA[nma]=manu_flag;//本控制回路初次调用，切手动并初始化
    
	//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	pid_test=0;
	if(pid_loop[0]>=0){
		if(pidloop[pid_loop[0]].pid[1]>9999.0)pid_test=1;
    }
	if(pid_loop[1]>=0){
		if(pidloop[pid_loop[1]].pid[1]>9999.0)pid_test=2;
    }

	fw_cycle=80.0;kp0=10000.0;
	if(pid_loop[0]>=0){
		for(i=0;i<5;i++) if(i!=1 && pid_test!=1)fw_cycle=(short)max(fw_cycle,1.2*pidloop[pid_loop[i]].pid[1]);
		kp0=pidloop[pid_loop[0]].pid[0];
	}
	else{fw_cycle=fzloop[fz_loop[0]].fzst[8];kp0=fzloop[fz_loop[0]].fzst[9];}
	if(1==pid_test)fw_cycle=60;
	if(xz_xh>=0 && xz_xh<xz_num)fw_cycle=(short)max(1.0,xz[xz_xh].xz[26]);

	sd=MA[nma];
	if(zxq->zxqdd[nao])aopoint[nao].av=aipoint[nfw].av;//执行器点动，  AO跟踪阀位
	else zxq->fdao[nao]=0.0;                           //执行器非点动，脉冲输出清零 
	fw_his[iloop][0]=aipoint[nfw].av;


	if(aipoint[nfw].nRet!=0)   fw_erro_cont[iloop]++;
	else                       fw_erro_cont[iloop]=0;
	if(fw_erro_cont[iloop]>100)fw_erro_cont[iloop]=100;
	
	if(aipoint[ny0].nRet!=0)   y0_erro_cont[iloop]++;
	else                       y0_erro_cont[iloop]=0;
	if(y0_erro_cont[iloop]>100)y0_erro_cont[iloop]=100;
	if(aipoint[ny1].nRet!=0)   y1_erro_cont[iloop]++;
	else                       y1_erro_cont[iloop]=0;
	if(y1_erro_cont[iloop]>100)y1_erro_cont[iloop]=100;

	if(cont0[iloop]>0)  cont0[iloop]--;
	if(cont1[iloop]>0)  cont1[iloop]--;
	if(cont_zn[iloop]<0)cont_zn[iloop]++;
	if(cont_zn[iloop]>0)cont_zn[iloop]--;
    if(cont_zt[iloop]>0)cont_zt[iloop]--;
    if(cont_zt[iloop]<0)cont_zt[iloop]++;
	if(cont_jws_sc1[iloop]>0)cont_jws_sc1[iloop]--;
	if(cont_jws_sc2[iloop]>0)cont_jws_sc2[iloop]--;
	for(i=0;i<2;i++){
		if(cont_fb0_delay[iloop][i]>0)cont_fb0_delay[iloop][i]--;
		if(cont_fb0_delay[iloop][i]<0)cont_fb0_delay[iloop][i]++;
		if(cont_fb1_delay[iloop][i]>0)cont_fb1_delay[iloop][i]--;
		if(cont_fb1_delay[iloop][i]<0)cont_fb1_delay[iloop][i]++;
	}
	
	
    //计算控制器
	aopoint[nao].av=max(aopoint[nao].av,aipoint[nfw].fLimitLow);
	aopoint[nao].av=min(aopoint[nao].av,aipoint[nfw].fLimitHigh);
	if(xz_xh>=0 && xz_xh<xz_num && pid_test!=1){
		if(     aopoint[nao].av<xz[xz_xh].xz[0])controler0=0;//1区,pid0
		else if(aopoint[nao].av<xz[xz_xh].xz[1])controler0=2;//2区,pid2
		else if(aopoint[nao].av<xz[xz_xh].xz[2])controler0=3;//3区,pid3
		else if(aopoint[nao].av<xz[xz_xh].xz[3])controler0=4;//4区,pid4
		else                                    controler0=5;//100,pid5
		jws_fhjs=(short)xz[xz_xh].xz[28];
	}
	else{
		controler0=0;
		jws_fhjs=1;
	}

	switch(MOD[modxh]){
		case out_loop_control:
			 break;
		case in_loop_control: 
			 SP[nsp1]=aipoint[ny1].av;
			 break;
		default: break;
	}
	
	top_time=5*fw_cycle;
	if(top_time>30000)top_time=30000;
	if(top_time<10)   top_time=10;
	
	//计算外、内环偏差
	e1=SP[nsp1]-aipoint[ny1].av;
	e0=SP[nsp0]-aipoint[ny0].av;
	de1=e1-e1_1[iloop];
	de0=e0-e0_1[iloop];

	//计算内环输出补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[iloop][i]!=j || ifb0_ret_1[iloop][i]!=aipoint[j].nRet)cont_fb0_delay[iloop][i]=60;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[iloop][i];
			bb=fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb;
			if(fabs(aa)<bb && 0==aipoint[j].nRet && 0==cont_fb0_delay[iloop][i])fb0=fb0+aa*looppara[iloop].fb0[i];
			fb0_1[iloop][i]=aipoint[j].av;
			ifb0_ret_1[iloop][i]=aipoint[j].nRet;
		}
		else{
			fb0_1[iloop][i]=0.0;
			ifb0_ret_1[iloop][i]=0;
		}
		ifb0_1[iloop][i]=j;
	}
	if(1==pid_test)fb0=0.0;
	
	//计算外环输出补偿
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(ifb1_1[iloop][i]!=j || ifb1_ret_1[iloop][i]!=aipoint[j].nRet)cont_fb1_delay[iloop][i]=60;//初次加入前馈，无扰
			aa=aipoint[j].av-fb1_1[iloop][i];
			bb=fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb;
			if(fabs(aa)<bb && 0==aipoint[j].nRet && 0==cont_fb1_delay[iloop][i])fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[iloop][i]=aipoint[j].av;
			ifb1_ret_1[iloop][i]=aipoint[j].nRet;
		}
		else{
			fb1_1[iloop][i]=0.0;
		    ifb1_ret_1[iloop][i]=0;
		}
        ifb1_1[iloop][i]=j;
	}
	if(2==pid_test)fb1=0.0;
	
	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		zxq->fdao[nao]=0.0;
		
		e1_1[iloop]=e1;
		ud1_1[iloop]=0.0;
		cont1[iloop]=1;

		e0_1[iloop]=e0;

		for(i=0;i<fw_his_time;i++){
			fw_his[iloop][i]     =aipoint[nfw].av;
	        fw_aver_his[iloop][i]=aipoint[nfw].av;
			ao_his[iloop][i]     =aopoint[nao].av;
		}

        y0_erro_cont[iloop]=0;
        y1_erro_cont[iloop]=0;
		y0_1[iloop]=aipoint[ny0].av;
		
		sd_1[iloop]=sd;
		ud0_1[iloop]=0.0;
		cont0[iloop]=1;
		cont_top[iloop]=0;
		cont_zn[iloop]=0;
		cont_zt[iloop]=0;
	    if(MOD[modxh]==out_loop_control)SP[nsp0]=aipoint[ny0].av;//外环控制，内环给定跟踪反馈
		sp1_1[iloop]=SP[nsp1];
		
		for(i=0;i<2;i++){
			cont_fb0_delay[iloop][i]=0;
			cont_fb1_delay[iloop][i]=0;
		}
		return;
	}

	//AO卡塞计算
	cont_ao_ks=0;
	aoks_time=(short)min(61.0,fw_his_time-1);
	for(j=0;j<aoks_time;j++){
		aa=ao_lc*5.0;bb=ao_lc*1.5;
		if((ao_his[iloop][j]-fw_his[iloop][j])> aa && fabs(fw_his[iloop][j]-fw_his[iloop][aoks_time])<bb)cont_ao_ks++; //开卡塞计时
        if((ao_his[iloop][j]-fw_his[iloop][j])<-aa && fabs(fw_his[iloop][j]-fw_his[iloop][aoks_time])<bb)cont_ao_ks--; //关卡塞计时
	}

    //计算FW时间平均值
	aa=0.0;j=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<j;i++)aa=aa+fw_his[iloop][i];
	fw_aver_his[iloop][0]=aa/(float)j;

	//阀位振荡幅度
	j=(short)min(3*fw_cycle,fw_his_time);
	aa=0.0;bb=100000.0;
	for(i=0;i<j;i++){aa=max(aa,fw_his[iloop][i]);bb=min(bb,fw_his[iloop][i]);}
	det_fw_max=aa-bb;
	
	//阀位震荡次数
	if(xz_xh>=0 && xz_xh<xz_num)aa=xz[xz_xh].xz[27];
	else if(pid_loop[0]>=0)     aa=max(1.5,0.25*det_fw_max);
	else if( fz_loop[0]>=0)     aa=fzloop[fz_loop[0]].fz[3][0];
	else                        aa=100.0;
	fw_hgh_cs=0;fw_low_cs=0;k=0;
	j=(short)min(10*fw_cycle,(fw_his_time-1));
	for(i=j;i>0;i--){
		if(k!= 1 && fw_his[iloop][i]<(fw_aver_his[iloop][i]+aa) && fw_his[iloop][i-1]>(fw_aver_his[iloop][i-1]+aa)){fw_hgh_cs++;k= 1;}//越上限
		if(k!=-1 && fw_his[iloop][i]>(fw_aver_his[iloop][i]-aa) && fw_his[iloop][i-1]<(fw_aver_his[iloop][i-1]-aa)){fw_low_cs++;k=-1;}//越下限
	}
	//阀门消振
	k=7;
	if(fw_hgh_cs>=k && fw_low_cs>=k && 0==cont_zn[iloop])cont_zn[iloop]=3*fw_cycle;

	if(pid_test>0) cont_zn[iloop]=-10*fw_cycle;//内环pid参数整定，取消阻尼
	if(2==pid_test)cont_zt[iloop]=-10*fw_cycle;//外环pid参数整定，取消暂态

	
	//减温水暂态过程快速控制:主汽温度高、低且变化快，外环暂态，内环快速控制
	if(xz_xh>=0 && xz_xh<xz_num)aa=max(0.01,xz[xz_xh].xz[4]);
	else                        aa=5.0;
	if(kp0<-0.0001 && (e1<-aa || (e1>aa && fabs(de1)>0.05)) && 0==cont_zt[iloop]){
		e1_1[iloop]=0.5*e1;
		cont_zt[iloop]= 3*fw_cycle;
		cont_zn[iloop]=-10*fw_cycle;//暂态过程中延时阻尼判断     
	}
	
	if(cont_zn[iloop]>0)zn_xs=0.3;//振荡过程中阻尼控制
	else                zn_xs=1.0;
	if(zhifxt_qt!=0 && pidloop[pid_loop[controler0]].pid[0]<0.0)zn_xs=1.0;//制粉系统启停过程中，减温水控制非阻尼

	//计算回路手自动
	if(sd==auto_flag){
	    j=1;
		if(AOTYPE_PULSE==aopoint[nao].wType)zxq->zxqdd[nao]=1;//执行器点动控制
		if(cont_dgs)zxq->zxqdd[nao]=0;//倒给水过程中，执行器非点动
		if(!cont_dgs){//非倒给水
			if(fw_erro_cont[iloop]>10){//阀位信号故障
				sd=manu_flag;                                   
			    loop[iloop].wCutWarn=20;
				j=0;
			}
			else{//阀位信号正常
				if(fabs(fw_his[iloop][0]-fw_his[iloop][1])>(ao_lc*looppara[iloop].fDifferFw)){//阀位突变
					sd=manu_flag;                                
			        loop[iloop].wCutWarn=21;
				    j=0;
			    }
			    else if(fabs(aopoint[nao].av-aipoint[nfw].av)>(ao_lc*looppara[iloop].fDifferFw)){//|AO-FW|越限
				    sd=manu_flag;
	                loop[iloop].wCutWarn=22;
		            aopoint[nao].av=aipoint[nfw].av;
		        }
			}
		    if((ai_run_h[nfw]-ai_run_l[nfw])<(5.0*ao_lc)){//阀位运行上限设置错误
				sd=manu_flag;
		        loop[iloop].wCutWarn=29;
			}
		}

		if(aoks_time==cont_ao_ks || -aoks_time==cont_ao_ks){//阀门卡塞，切手动，AO跟踪阀位
			sd=manu_flag;
	        loop[iloop].wCutWarn=25;
		    if(1==j)aopoint[nao].av=aipoint[nfw].av;
	    }
		
		if(y0_erro_cont[iloop]>5 || -56==aipoint[ny0].nRet){//内环信号AI故障
			sd=manu_flag;
			loop[iloop].wCutWarn=30;
		    if(1==j)aopoint[nao].av=aipoint[nfw].av;
		}
		else if(fabs(e0)>looppara[iloop].fDifferInner  && !cont_dgs){//内环e0越限
			sd=manu_flag;
			loop[iloop].wCutWarn=31;
		    if(1==j)aopoint[nao].av=aipoint[nfw].av;
		}
			
		if(MOD[modxh]==out_loop_control){
			if(y1_erro_cont[iloop]>5 || -56==aipoint[ny1].nRet){//外环信号AI故障
				sd=manu_flag;
				loop[iloop].wCutWarn=40;
		        if(1==j)aopoint[nao].av=aipoint[nfw].av;
			}
			else if(fabs(e1)>looppara[iloop].fDifferOuter){//外环e1越限
				sd=manu_flag;
				loop[iloop].wCutWarn=41;
		        if(1==j)aopoint[nao].av=aipoint[nfw].av;
			}
		}
		
		if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
			sd=manu_flag;
			loop[iloop].wCutWarn=200;
		}
	}
/*	实践证明无意义，其它各项目均未采纳，运行正常。2017-12经与张德鸿研究，取消
	//扬子给水程控切手动，阀门置点动，2010赵东晓提出，
	if(ids_xh>=0 && ids_xh<ids_num && auto_flag==sd_1[iloop] && manu_flag==sd && loop[iloop].wCutWarn>0){
		j=ids[ids_xh].PointID[0];
		if(type_ao == ids[ids_xh].PointType[0] && j>=0 && j<ao_num)zxq->zxqdd[j]=1;
		j=ids[ids_xh].PointID[1];
		if(type_do == ids[ids_xh].PointType[1] && j>=0 && j<do_num)SetDO(j,1);
	}
*/
    //AO到限计算
    ao_top= 0;//正常
	if(zxq->zxqdd[nao])aa=0.010*fabs(aipoint[nfw].fLimitHigh-aipoint[nfw].fLimitLow);
	else               aa=0.005*fabs(aipoint[nfw].fLimitHigh-aipoint[nfw].fLimitLow);
	if(auto_flag==sd){
		if(     aopoint[nao].av>(aipoint[nfw].fRunHigh-aa))ao_top= 1;//上限
		else if(aopoint[nao].av<(aipoint[nfw].fRunLow +aa))ao_top=-1;//下限
	}

	
	//自动模拟实验，AO到限，改变SP值，重复运行
	if(kp0>0.0)aa=10.0;//给水
	else       aa=-2.0;//减温水
	if(auto_test>=1 &&  ao_top== 1 && cont_top[iloop]>top_time){SP[nsp1]=aipoint[ny1].av-aa;e1=-aa;e1_1[iloop]=-aa;}
   	if(auto_test>=1 &&  ao_top==-1 && cont_top[iloop]>top_time){SP[nsp1]=aipoint[ny1].av+aa;e1= aa;e1_1[iloop]= aa;}
	if(auto_test_1<1 && auto_test>=1 && 8==aipoint[nfw].ChannelType){//ai来自自动
		aopoint[nao].av=0.5*(ai_run_h[nfw]+ai_run_l[nfw]);
		aipoint[nfw].nRet=0;
	}

	//自动控制循环体    
	if(auto_flag==sd){//回路为自动状态
		if(cont1[iloop]){
			display1=0;
			du1=0.0;
		}
		else{
			display1=1;
			if(pid_loop[1]>=0){//PID控制方式
				cont1[iloop]=(short)max(1,pidloop[pid_loop[1]].pid[4]);
			    du1=pid(
			    		pidloop[pid_loop[1]].pid[0],pidloop[pid_loop[1]].pid[1],
				        pidloop[pid_loop[1]].pid[2],pidloop[pid_loop[1]].pid[3],
				        pidloop[pid_loop[1]].pid[4],pidloop[pid_loop[1]].pid[5],
				        pidloop[pid_loop[1]].pid[6],pidloop[pid_loop[1]].pid[7],
				        pidloop[pid_loop[1]].pid[8],&e1, &e1_1[iloop], &ud1_1[iloop]);
			}
			else{//Fuzzy 控制方式
				du1=fuzzy(fz_loop[1], e1, de1);
				if(fabs(du1)>0.00001)cont1[iloop]=(short)max(1,fzloop[fz_loop[1]].fzst[8]);
				else                 cont1[iloop]=1;
			}
		}
		du1=du1+fb1;
	    
		if(MOD[modxh]==out_loop_control){//若外环自动
			//AO到限，限制SP[nsp0]变化
			if(fabs(sp1_1[iloop]-SP[nsp1])<0.00001){
		        if(ao_top>0 && (du1*kp0)>0.0)du1=0.0;
		        if(ao_top<0 && (du1*kp0)<0.0)du1=0.0;
			}
        			
			//e0偏差过大，限制SP[nsp0]变化，防止内环振荡
			aa=min(0.5*looppara[iloop].fDifferInner,pidloop[pid_loop[controler0]].pid[3]);
			if(SP[nsp0]>(aipoint[ny0].av+aa) && pidloop[pid_loop[controler0]].pid[8]>999 && du1>0.0)du1=0.0;
			if(SP[nsp0]<(aipoint[ny0].av-aa) && pidloop[pid_loop[controler0]].pid[8]>999 && du1<0.0)du1=0.0;

			SP[nsp0]=SP[nsp0]+du1;
			
			//AO到限计时
			if(kp0<-0.00001){
			     if(auto_test>=1)aa=0.01;
			     else            aa=3.0;
				if(-1==ao_top){    //减温门全关
					if(e1>aa)                     cont_top[iloop]++;//主汽温度很低，计时
					else if(e1>2.0 && de1>0.00001)cont_top[iloop]++;//主汽温度略低且下降，计时
					else                          cont_top[iloop]=0;
					if(e1<3.0 && (aipoint[ny0].av-y0_1[iloop])>(du1+0.1) && 0==auto_test)cont_top[iloop]=0;//内环上升快，解除SP0跟踪
				}
				else if(1==ao_top){//减温门全开
					if(e1<-aa)                    cont_top[iloop]++;//主汽温度高高，计时
					else if(e1<-2.0 && de1< 0.001)cont_top[iloop]++;//主汽温度较高且下降慢，计时
					else if(e1<-1.5 && de1<-0.001)cont_top[iloop]++;//主汽温度略高且上升，计时
					else                          cont_top[iloop]=0;
				}
				else                              cont_top[iloop]=0;
			}
			else{
			    if(auto_test>=1)aa=0.01;
			    else            aa=10.0;
				if(     -1==ao_top && e1<-aa)cont_top[iloop]++;
				else if( 1==ao_top && e1> aa)cont_top[iloop]++;
				else                         cont_top[iloop]=0;
			}
			if(cont_top[iloop]>10*top_time)cont_top[iloop]=10*top_time;
				
			//AO长时间到限：内环跟踪;
			if(cont_top[iloop]>=top_time){SP[nsp0]=aipoint[ny0].av;e0_1[iloop]=0.0;cont_zn[iloop]=-3*fw_cycle;}
/*			
			//内环给定限幅，防止切手动
			aa=0.7*looppara[iloop].fDifferInner;
			SP[nsp0]=max(SP[nsp0],(aipoint[ny0].av-aa));
			SP[nsp0]=min(SP[nsp0],(aipoint[ny0].av+aa));
*/		
			if(SP[nsp0]>aipoint[ny0].fRunHigh)SP[nsp0]=aipoint[ny0].fRunHigh;
		    if(SP[nsp0]<aipoint[ny0].fRunLow) SP[nsp0]=aipoint[ny0].fRunLow;
		}
		
		//内环自动
		e0=SP[nsp0]-aipoint[ny0].av;
		if(cont0[iloop]){
			display0=0;
			du0=0.0;
		}
		else{
			display0=1;
			if(pid_loop[controler0]>=0){//PID控制方式
				cont0[iloop]=(short)max(1,pidloop[pid_loop[controler0]].pid[4]);
				du0=pid(zn_xs*pidloop[pid_loop[controler0]].pid[0],pidloop[pid_loop[controler0]].pid[1],
					          pidloop[pid_loop[controler0]].pid[2],pidloop[pid_loop[controler0]].pid[3],
				              pidloop[pid_loop[controler0]].pid[4],pidloop[pid_loop[controler0]].pid[5],
				              pidloop[pid_loop[controler0]].pid[6],pidloop[pid_loop[controler0]].pid[7],
				              pidloop[pid_loop[controler0]].pid[8],&e0, &e0_1[iloop], &ud0_1[iloop]);
			}
			else{           //Fuzzy 控制方式
				du0=fuzzy(fz_loop[0], e0, de0);
			    if(fabs(du0)>0.00001)cont0[iloop]=(short)max(0,fzloop[fz_loop[0]].fzst[8]);
			    else                 cont0[iloop]=1;
			}
		}
		du0=du0+fb0;
		if(top_time==cont_top[iloop])du0=0.0;//阀门到限，内环SP0初次跟踪y0，减温门保持。2013-11-29公司
	}
	else{ //回路为手动控制状态
	    if(out_loop_control==MOD[modxh])SP[nsp0]=aipoint[ny0].av;
		else                            SP[nsp1]=aipoint[ny1].av;
		e1_1[iloop]=e1;
		e0_1[iloop]=e0;

		display1=1;
		display0=1;

		du1=0.0;
		ud1_1[iloop]=0.0;
		cont1[iloop]=0;

		du0=0.0;
		ud0_1[iloop]=0.0;
		cont0[iloop]=0;
		cont_top[iloop]=0;
		cont_zn[iloop]=-10*fw_cycle;
		cont_zt[iloop]=0;
	}
	
	//计算AO输出、限幅及保护
	if(sd==auto_flag && 0==first_call_con_1){
		if((aopoint[nao].av-aipoint[nfw].av)> (0.7*ao_lc*looppara[iloop].fDifferFw) && du0>0.0)du0=0.0;
		if((aopoint[nao].av-aipoint[nfw].av)<-(0.7*ao_lc*looppara[iloop].fDifferFw) && du0<0.0)du0=0.0;

		aopoint[nao].av=aopoint[nao].av+du0*ao_lc;
			
		aa=ai_run_l[nfw];if(cont_dgs)aa=0.0;//倒给水过程中，给水门下限=0。
		bb=ai_run_h[nfw];
			
		aopoint[nao].av=max(aopoint[nao].av,aa);
		aopoint[nao].av=min(aopoint[nao].av,bb);

		if(fabs(aopoint[nao].av-ao_his[iloop][1])>ao_lc*looppara[iloop].fDifferFw){//AO算错，切手动，AO保持
			sd=manu_flag;
		    loop[iloop].wCutWarn=26;
			aopoint[nao].av=ao_his[iloop][1];
			du0=0.0;
		}

		if(zxq->zxqdd[nao]){
			zxq->fdao[nao]=zxq->fdao[nao]+du0*ao_lc;
		    if(aipoint[nfw].av<aa && zxq->fdao[nao]<-0.000001)zxq->fdao[nao]=0.0;
		    if(aipoint[nfw].av>bb && zxq->fdao[nao]> 0.000001)zxq->fdao[nao]=0.0;
			
			if(aipoint[nfw].av<(aa-3.0))zxq->fdao[nao]=zxq->fdao[nao]+0.05;
			if(aipoint[nfw].av>(bb+3.0))zxq->fdao[nao]=zxq->fdao[nao]-0.05;
		}
		
		//减温门关不严，强制关
		if(kp0<-0.00001){
			if(aipoint[nfw].av>0.1 && aipoint[nfw].av<1.5 && (e1+e0)>5.0 && e1>0.5 && e0>0.5 && 0==cont_jws_sc1[iloop] && 0==cont_jws_sc2[iloop]){
				if(zxq->zxqdd[nao])          {zxq->fdao[nao] =3.0;  cont_jws_sc1[iloop]=10;}
				else if(aopoint[nao].av<0.01){aopoint[nao].av=3.0;  cont_jws_sc1[iloop]=10;}
			}
			if(1==cont_jws_sc1[iloop] && 0==cont_jws_sc2[iloop]){
				if(zxq->zxqdd[nao])zxq->fdao[nao] =-10.0;	
				else               aopoint[nao].av=0.0;
				cont_jws_sc2[iloop]=120;
			}
		}
	}

	MA[nma]=sd;
	ao_his[iloop][0]=aopoint[nao].av;

	sd_1[iloop]=sd;

	//计算减温水负荷率jws_fh：
	jws_fh_i=0.0;
	if(kp0<-0.00001){
		if(auto_flag==sd){
			aa=aipoint[nfw].fRunHigh;
			jws_fh_i=min(100,100*aopoint[nao].av/aa);
			if(jws_fh_i>99.5 && e1<0.0)jws_fh_i=jws_fh_i-e1;
			jws_fh_i=max(0.0,jws_fh_i);
			jws_fh_i=min(110.0,jws_fh_i);
		}
		if(aipoint[ny1].av>aipoint[ny1].fRunHigh)jws_fh_i=120.0;
		if(1==jws_fhjs)jws_fh=max(jws_fh,jws_fh_i);
	}
	jws_fh=min(120.0,jws_fh);

	
	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		ProcessValue[1][0]=e1;
		ProcessValue[0][0]=e0;
		
		ProcessValue[1][1]=de1;
		ProcessValue[0][1]=de0;
		
		if(display1)ProcessValue[1][2]=du1;
		if(display0)ProcessValue[0][2]=du0;
		
		ProcessValue[1][3]=SP[nsp0];
		ProcessValue[0][3]=aopoint[nao].av;
		
		ProcessValue[1][4]=cont1[iloop];
		ProcessValue[0][4]=cont0[iloop];

		ProcessValue[1][5]=cont_zt[iloop];
		ProcessValue[0][5]=cont_top[iloop];//cont_ao_ks;
		
		ProcessValue[1][6]=controler0;
		if(pid_loop[0]>=0)ProcessValue[0][6]=pidloop[pid_loop[controler0]].pid[0];
		else              ProcessValue[0][6]=0.0;
		
		ProcessValue[1][7]=cont_zn[iloop];
		ProcessValue[0][7]=zn_xs;         
		
		ProcessValue[1][8]=det_fw_max;
		ProcessValue[0][8]=min(fw_hgh_cs,fw_low_cs);

		ProcessValue[1][9]=fb1;
		ProcessValue[0][9]=fb0;
 	   
		if(xz_xh>=0 && xz_xh<xz_num){
			if(1==(short)xz[xz_xh].xz[29]){
				ProcessValue[0][6]=ao_top;
			}
			if(2==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=ao_his[iloop][3*i];
					ProcessValue[0][i]=fw_his[iloop][3*i];
				}
			}
			if(3==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=fw_his[iloop][3*i];
					ProcessValue[0][i]=fw_aver_his[iloop][3*i];
				}
			}
			if(4==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					ProcessValue[1][i]=ao_his[iloop][3*i];
					ProcessValue[0][i]=fw_aver_his[iloop][3*i];
				}
			}
			if(5==(short)xz[xz_xh].xz[29]){ProcessValue[0][9]=fw_cycle;           ProcessValue[1][9]=pid_test;}
			if(6==(short)xz[xz_xh].xz[29]){ProcessValue[0][9]=cont_jws_sc1[iloop];ProcessValue[1][9]=cont_jws_sc2[iloop];}
			if(7==(short)xz[xz_xh].xz[29]) ProcessValue[0][9]=jws_fh_i;
			if(8==(short)xz[xz_xh].xz[29]){
				for(i=0;i<2;i++){
					for(j=0;j<10;j++)ProcessValue[i][j]=0.0;

					ProcessValue[i][0]=loop[iloop].nb0[i];
				    ProcessValue[i][1]=ifb0_1[iloop][i];
				    ProcessValue[i][2]=ifb0_ret_1[iloop][i];
				    ProcessValue[i][3]=cont_fb0_delay[iloop][i];

					ProcessValue[i][5]=loop[iloop].nb1[i];
				    ProcessValue[i][6]=ifb1_1[iloop][i];
				    ProcessValue[i][7]=ifb1_ret_1[iloop][i];
				    ProcessValue[i][8]=cont_fb1_delay[iloop][i];
				}
			}
		}
	}
	
	//存储阀门历史数据
	for(i=fw_his_time-1;i>0;i--){
		fw_his[iloop][i]=fw_his[iloop][i-1];
		ao_his[iloop][i]=ao_his[iloop][i-1];
	    fw_aver_his[iloop][i]=fw_aver_his[iloop][i-1];
	}
	sp1_1[iloop]=SP[nsp1];
	
	y0_1[iloop]=aipoint[ny0].av;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
