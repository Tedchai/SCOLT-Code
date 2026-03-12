/******************************** con_jws2.c ****************************************************************/
/* 本程序完成具有两个减温门的二级减温水回路自动控制；
   #1、#2减温门AO序号、减温器出口温度AI序号在IO点表中要连续排列；
   控制模式：0—主汽温度，1—导前温度；
   前馈补偿：内环补偿[0]——#1门输出补偿：      [1]——#2门输出补偿；
             外环补偿[0]——排粉机入口压力之和；[1]——给粉机转速;
   外环：主汽温度二选一，pid[0]，输出为内环减温器出口汽温的给定值；
   内环：AO[0]量程分区， 0-xz[0] 1区； xz[0-1] 2区  ； xz[1-2] 3区  ； xz[2-3] 4区  ；  xz[3]-100—饱和区；
                          pid[1]    ； pid[3]       ； pid[3]*xz[4] ； pid[3]*xz[5] ；
         AO[1]量程分区， 0-xz[15] 1区；xz[15-16] 2区； xz[16-17] 3区； xz[17-18] 4区；xz[18]-100—饱和区；
                          pid[2]     ；pid[4]       ； xz[19]*pid[4]； xz[20]*pid[4]； 
*/
#include "proj.h"
void con_jws2(const short iloop,const short nao_num)
{
	static float e1_1,ud1_1,e0_1[2],ud0_1[2],y0_aver_1;
	static float fb0_1[2],fb1_1[2],fw_his[2][fw_his_time],fw_aver_his[2][fw_his_time],ao_his[2][fw_his_time];
	static short cont1,cont0[2],cont_zn[2],cont_top,fw_erro_cont[2],cont_zt,cont_zt_1,ifb0_1[2],ifb1_1[2],cont_sc1[2],cont_sc2[2];

	float  e1=0,de1,du1=0,fb1,det_fw_max[2];
	float  e0[2],de0[2],du0[2],fb0[2],alfa[2],aa,bb,kp0_xs[2],jws_fh_i,y0_aver,zn_xs[2];
	short  nao[2],ny1,nsp1,ny0[2],nsp0[2],pid_loop[5],nfw[2],nma[2],sd[2],ao_top[2],fw_cycle;
	short  i,j,k,l,loop_auto,controler0[2],top_time,fw_h_cs[2],fw_l_cs[2],cont_ao_ks[2],pid_test[3];
	short  xz_xh,modxh,ao_top_num,zd_num,zd_xh;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	//计算内、外环控制器、被控量AI点及其设定值等序号
    for(i=0;i<5;i++)pid_loop[i]=-1;
	for(i=0;i<pid_state_num;i++)pid_loop[i]=loop[iloop].npidloop[i];//0—外环，1—甲内环，2—乙内环，3—甲内非线性，4—乙内非线性
	if(pid_loop[1]<0 || pid_loop[2]<0 || pid_loop[3]<0)             {loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无控制器
	if(pid_loop[4]<0)pid_loop[4]=pid_loop[3];//早期项目每个回路pid个数4，不够用;
	
	if(pid_loop[0]<0)                                               {loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//外环无控制器
	if(nao_num!=2)                                                  {loop[iloop].wCutWarn=3; loop_call[iloop]=0;return;}//AO个数错

	nao[0]=loop[iloop].nao;           if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4; loop_call[iloop]=0;return;}//内环AO点序号
	nao[1]=nao[0]+1;                  if(nao[1]<0 || nao[1]>=ao_num){loop[iloop].wCutWarn=4; loop_call[iloop]=0;return;}//内环AO点序号
	ny0[0]=loop[iloop].ny0;           if(ny0[0]<0 || ny0[0]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny0[1]=ny0[0]+1;                  if(ny0[1]<0 || ny0[1]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;               if(ny1<0   || ny1>=ai_num)   {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	for(i=0;i<2;i++){
		nsp0[i]=aipoint[ny0[i]].nSPPacketOffset;if(nsp0[i]<0 || nsp0[i]>=sp_num) {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	}
	nsp1=aipoint[ny1].nSPPacketOffset;    if(nsp1<0 || nsp1>=sp_num){loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	modxh=loop[iloop].nModxh;          if(modxh<0 || modxh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;              if(xz_xh<0 || xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	
	//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	if(pidloop[pid_loop[0]].pid[1]>9999.0)pid_test[2]=1;
	else                                  pid_test[2]=0;
	if(pidloop[pid_loop[1]].pid[1]>9999.0)pid_test[0]=1;
	else                                  pid_test[0]=0;
	if(pidloop[pid_loop[2]].pid[1]>9999.0)pid_test[1]=1;
	else                                  pid_test[1]=0;
	fw_cycle=(short)max(1.0,xz[xz_xh].xz[26]);
	
	zd_num=0;y0_aver=0.0;
	for(i=0;i<2;i++){
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		sd[i]=MA[nma[i]];
		if(auto_flag==sd[i]){
			zd_num++;
			y0_aver=y0_aver+aipoint[ny0[i]].av;
		}
		
		fw_his[i][0]=aipoint[nfw[i]].av;
		ao_his[i][0]=aopoint[nao[i]].av;

		if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，  AO跟踪阀位
		else                 zxq->fdao[nao[i]]=0.0;                //执行器非点动，脉冲输出清零 

		if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		else                       fw_erro_cont[i]=0;
		if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;
	}
	if(zd_num>0)y0_aver=y0_aver/(float)zd_num;
	else        y0_aver=(aipoint[ny0[0]].av+aipoint[ny0[1]].av)/2.0; 

	for(i=0;i<2;i++){
		if(cont0[i]>0)cont0[i]--;
		if(cont_zn[i]>0)cont_zn[i]--;
		if(cont_zn[i]<0)cont_zn[i]++;
	}
	if(cont1>0)   cont1--;
	if(cont_zt>0) cont_zt--;
	if(cont_zt<0) cont_zt++;
	for(i=0;i<2;i++){
		if(cont_sc1[i]>0)cont_sc1[i]--;
		if(cont_sc2[i]>0)cont_sc2[i]--;
	}


    //计算控制器
	for(i=0;i<2;i++){
	    aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].fLimitLow);
	    aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].fLimitHigh);
		k=15*i;
		if(0==zhifxt_qt && aopoint[nao[i]].av<xz[xz_xh].xz[k+0]){kp0_xs[i]=1.0;                       controler0[i]=1+i;}//1区,pid1、pid2。
		else if(           aopoint[nao[i]].av<xz[xz_xh].xz[k+1]){kp0_xs[i]=1.0;                       controler0[i]=3+i;}//2区,pid3、pid4。
		else if(           aopoint[nao[i]].av<xz[xz_xh].xz[k+2]){kp0_xs[i]=max(0.0,xz[xz_xh].xz[k+4]);controler0[i]=3+i;}//3区,pid3、pid4。
		else if(           aopoint[nao[i]].av<xz[xz_xh].xz[k+3]){kp0_xs[i]=max(0.0,xz[xz_xh].xz[k+5]);controler0[i]=3+i;}//4区,pid3、pid4。
		else                                                    {kp0_xs[i]=max(0.0,xz[xz_xh].xz[k+6]);controler0[i]=3+i;}//100,pid3、pid4。
	}
	
	top_time=5*fw_cycle;
	if(top_time>30000)top_time=30000;
	if(top_time<10)   top_time=10;
	
	//计算外、内环偏差
	e1=SP[nsp1]-aipoint[ny1].av;
	de1=e1-e1_1;
	for(i=0;i<2;i++){
		e0[i]=SP[nsp0[i]]-aipoint[ny0[i]].av;
	    de0[i]=e0[i]-e0_1[i];
	}

	//计算内环输出补偿——减温水流量，防止截门区内减温门震荡
	for(i=0;i<2;i++){//fb0[0]—#1减温门，fb0[1]—#2减温门
		fb0[i]=0.0;
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[i]!=j)aa=0.0;//初次加入前馈，无扰
			else            aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb0[i]=aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
		ifb0_1[i]=j;
	    if(1==pid_test[i])fb0[i]=0.0;
	}
	
	//计算外环输出补偿
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(ifb1_1[i]!=j)aa=0.0;//初次加入前馈，无扰
			else            aa=aipoint[j].av-fb1_1[i];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[i]=aipoint[j].av;
		}
		else fb1_1[i]=0.0;
        ifb1_1[i]=j;
	}
	if(e1<-5.0 && fb1>0.0)fb1=0.0;//温度高，前馈不加 
	if(e1> 5.0 && fb1<0.0)fb1=0.0;//温度低，前馈不减 
	if(1==pid_test[2])fb1=0.0;

	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		e1_1=e1;
		ud1_1=0.0;
		cont1=1;
		for(i=0;i<2;i++){
			if(1==zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=0.0;
		    e0_1[i]=e0[i];
		    ud0_1[i]=0.0;
		    cont0[i]=1;
			fw_erro_cont[i]=0;
		}

		for(i=0;i<2;i++){
			for(j=0;j<fw_his_time;j++){
				fw_his[i][j]=fw_his[i][0];
				ao_his[i][j]=ao_his[i][0];
				fw_aver_his[i][j]=fw_aver_his[i][0];
			}
			cont_zn[i]=0;
		}

		cont_top=0;
		cont_zt=0;
	    cont_zt_1=cont_zt;
		y0_aver_1=y0_aver;
		return;
	}

	//计算FW时间平均值
	k=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<2;i++){
		aa=0.0;
		for(j=0;j<k;j++)aa=aa+fw_his[i][j];
		fw_aver_his[i][0]=aa/(float)k;
	}
	
	//统计阀门震荡次数
	for(i=0;i<2;i++){
		//阀门震荡幅度
		k=(short)min(3*fw_cycle,fw_his_time);
	    aa=0.0;bb=100000.0;
	    for(j=0;j<k;j++){aa=max(aa,fw_his[i][j]);bb=min(bb,fw_his[i][j]);}
	    det_fw_max[i]=aa-bb;
		
	    //阀位震荡次数
	    aa=xz[xz_xh].xz[27];
	    fw_h_cs[i]=0;fw_l_cs[i]=0;l=0;
		k=(short)min(10*fw_cycle,(fw_his_time-1));
	    for(j=k;j>0;j--){
		    if(l!= 1 && fw_his[i][j]<(fw_aver_his[i][j]+aa) && fw_his[i][j-1]>(fw_aver_his[i][j-1]+aa)){fw_h_cs[i]++;l= 1;}//越上限
		    if(l!=-1 && fw_his[i][j]>(fw_aver_his[i][j]-aa) && fw_his[i][j-1]<(fw_aver_his[i][j-1]-aa)){fw_l_cs[i]++;l=-1;}//越下限
	    }
	    //阀门消振
	    k=7;
	    if(fw_h_cs[i]>=k && fw_l_cs[i]>=k && 0==cont_zn[i])cont_zn[i]=  3*fw_cycle;
		if(1==pid_test[i])                                 cont_zn[i]=-10*fw_cycle;//内环整定PID参数震荡实验，取消“消振”功能。
	}

    if((pid_test[0]+pid_test[1]+pid_test[2])>0)cont_zt=-10*fw_cycle;  //内外环PID参数整定，外环不进入暂态过程
	
	//暂态过程快速控制:主汽温度高、低且变化快，外环暂态，内环快速控制
	if((e1<-xz[xz_xh].xz[7] || (e1>xz[xz_xh].xz[7] && fabs(de1)>0.05)) && 0==cont_zt){
		if(0==zhifxt_qt)e1_1=0.0;
		cont_zt=3*fw_cycle;	
		for(i=0;i<2;i++)cont_zn[i]=-10*fw_cycle;//暂态过程中延时阻尼判断
	}
 	for(i=0;i<2;i++){
		if(cont_zn[i]>0 && 0==zhifxt_qt)zn_xs[i]=0.3;//制粉系统稳定，振荡过程中阻尼控制
	    else                            zn_xs[i]=1.0;
	}
   
	//计算回路手自动
	zd_num=0;zd_xh=0;
	for(i=0;i<2;i++){
		if(sd[i]==auto_flag && 0==pid_test[i]){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(fabs(fw_his[i][1]-fw_his[i][0])>looppara[iloop].fDifferFw){//阀位信号突变
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=21;
			}
			else if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//|AO-FW|越限，切手动
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=22;
			}
			
			if((aipoint[nfw[i]].fRunHigh-aipoint[nfw[i]].fRunLow)<5.0){//阀位运行上限设置错误
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=29;
			}
			
			if(aipoint[ny0[i]].nRet!=0 || -56==aipoint[ny0[i]].nRet){//内环y0故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
			}
			else if(fabs(e0[i])>looppara[iloop].fDifferInner){//内环e0越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=31;
			}

			if(MOD[modxh]==out_loop_control){
				if(aipoint[ny1].nRet!=0 || -56==aipoint[ny1].nRet){//外环y1故障
					sd[i]=manu_flag;
					loop[iloop].wCutWarn=40;
				}
				else if(fabs(e1)>looppara[iloop].fDifferOuter){//外环e1越限
					sd[i]=manu_flag;
					loop[iloop].wCutWarn=41;
				}
			}
			
			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
		if(sd[i]==auto_flag){zd_xh=i;zd_num++;}
	}
    if(zd_num)loop_auto=auto_flag;
	else      loop_auto=manu_flag;

	
    //减温水门到限计算
	ao_top_num=0;k=0;
	for(i=0;i<2;i++){
		ao_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].fRunLow +0.5))ao_top[i]=-1;
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].fRunHigh-0.5))ao_top[i]= 1;
		}
		if( 1==ao_top[i]){ao_top_num++;k++;}
		if(-1==ao_top[i]){ao_top_num--;k++;}
	}

/* 2018-01-15吉化#6炉，甲全开，乙全关，矛盾，切手动报警，取消	
	if(2==k && 0==ao_top_num){
		for(i=0;i<2;i++){
			aopoint[nao[i]].av=(aopoint[nao[0]].av+aopoint[nao[1]].av)/2.0;
			ao_his[i][0]=aopoint[nao[i]].av;
		}
	}
*/

	//自动模拟实验，AO到限，改变SP值，重复运行
	aa=min(1.0,0.5*looppara[iloop].fDifferOuter);
	if(auto_test>=1 &&  ao_top_num== zd_num && zd_num>0 && cont_top>top_time){SP[nsp1]=aipoint[ny1].av+aa;e1= aa;e1_1= aa;}
	if(auto_test>=1 &&  ao_top_num==-zd_num && zd_num>0 && cont_top>top_time){SP[nsp1]=aipoint[ny1].av-aa;e1=-aa;e1_1=-aa;}
		
	//自动控制循环体    
	du1=0.0;for(i=0;i<2;i++)alfa[i]=0.0;
	if(auto_flag==loop_auto){//外环自动
		if(!cont1){
			cont1=(short)max(1,pidloop[pid_loop[0]].pid[4]);
			du1=pid(pidloop[pid_loop[0]].pid[0],pidloop[pid_loop[0]].pid[1],
			        pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
				    pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
			        pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
			        pidloop[pid_loop[0]].pid[8],&e1, &e1_1, &ud1_1);
		}
		du1=du1+fb1;
		if(MOD[modxh]==out_loop_control){
			if(2==zd_num){
				if(fabs(SP[nsp0[0]]-SP[nsp0[1]])<0.5){alfa[0]=0.5;alfa[1]=0.5;}
				else{
					if(du1>0.0){
						if(SP[nsp0[0]]>SP[nsp0[1]])alfa[1]=1.0;
				        else                       alfa[0]=1.0;
				    }
				    else{
						if(SP[nsp0[0]]>SP[nsp0[1]])alfa[0]=1.0;
				        else                       alfa[1]=1.0;
				    }
				}
				if(du1<0.0){
					if(ao_top[0]>0){alfa[0]=0.0;if(ao_top[1]<1)alfa[1]=1.0;}
					if(ao_top[1]>0){alfa[1]=0.0;if(ao_top[0]<1)alfa[0]=1.0;}
				}
				else{
					if(ao_top[0]<0){alfa[0]=0.0;if(ao_top[1]>-1)alfa[1]=1.0;}
					if(ao_top[1]<0){alfa[1]=0.0;if(ao_top[0]>-1)alfa[0]=1.0;}
				}
			}
			else{
				for(i=0;i<2;i++){
					if(auto_flag==sd[i])alfa[i]=1.0;
					if((1==ao_top[i] && du1<0.0) || (-1==ao_top[i] && du1>0.0))alfa[i]=0.0;
				}
			}
			
			for(i=0;i<2;i++)SP[nsp0[i]]=SP[nsp0[i]]+alfa[i]*du1;

			//减温门长时间到限：内环跟踪;
			if(auto_test>=1)aa=0.01;
			else            aa=3.0;
			if(ao_top_num==-zd_num){    //减温门全关
				if(e1>aa)                    cont_top++;//主汽温度很低，计时
				else if(e1>2.0 && de1>-0.001)cont_top++;//主汽温度较低且上升慢，计时
				else if(e1>1.5 && de1> 0.001)cont_top++;//主汽温度略低且下降，计时
				else                         cont_top=0;
				if(e1<3 && (y0_aver-y0_aver_1)>(du1+0.1) && 0==auto_test)cont_top=0;//内环上升快，解除SP0跟踪
			}
			else if(ao_top_num==zd_num){//减温门全开
				if(e1<-aa)                    cont_top++;//主汽温度很高，计时
				else if(e1<-2.0 && de1< 0.001)cont_top++;//主汽温度较高且下降慢，计时
				else if(e1<-1.5 && de1<-0.001)cont_top++;//主汽温度略高且上升，计时
				else                          cont_top=0;
				if(e1>-3 && (y0_aver-y0_aver_1)<-(du1+0.1) && 0==auto_test)cont_top=0;//内环下降快，解除SP0跟踪
			}
			else                              cont_top=0;
			if(cont_top>10*top_time)cont_top=10*top_time;
			
			for(i=0;i<2;i++){
			    if(cont_top>=top_time){SP[nsp0[i]]=aipoint[ny0[i]].av;e0_1[i]=0.0;cont_zn[i]=-3*fw_cycle;}//AO长时间到限：内环跟踪;
/*				
				aa=0.7*looppara[iloop].fDifferInner;
                SP[nsp0[i]]=min(SP[nsp0[i]],(aipoint[ny0[i]].av+aa));
                SP[nsp0[i]]=max(SP[nsp0[i]],(aipoint[ny0[i]].av-aa));
*/              
				SP[nsp0[i]]=min(SP[nsp0[i]],aipoint[ny0[i]].fRunHigh);
                SP[nsp0[i]]=max(SP[nsp0[i]],aipoint[ny0[i]].fRunLow);
			}
		}
	}
	else{//外环手动
//		SP[nsp1]=aipoint[ny1].av;
		e1_1=e1;
		ud1_1=0.0;
		cont1=0;
		cont_top=0;	
		cont_zt=0;
	}

    //内环控制
    for(i=0;i<2;i++){
		e0[i]=SP[nsp0[i]]-aipoint[ny0[i]].av;
		du0[i]=0.0;
		if(auto_flag==sd[i]){
			if(!cont0[i]){
				cont0[i]=(short)max(1,pidloop[pid_loop[controler0[i]]].pid[4]);
				aa=kp0_xs[i]*zn_xs[i];
			    du0[i]=pid(
					    aa*pidloop[pid_loop[controler0[i]]].pid[0],pidloop[pid_loop[controler0[i]]].pid[1],
			               pidloop[pid_loop[controler0[i]]].pid[2],pidloop[pid_loop[controler0[i]]].pid[3],
			               pidloop[pid_loop[controler0[i]]].pid[4],pidloop[pid_loop[controler0[i]]].pid[5],
				           pidloop[pid_loop[controler0[i]]].pid[6],pidloop[pid_loop[controler0[i]]].pid[7],
				           pidloop[pid_loop[controler0[i]]].pid[8],&e0[i], &e0_1[i], &ud0_1[i]);
			}
			du0[i]=du0[i]+fb0[i];
			if(top_time==cont_top)du0[i]=0.0;//阀门到限，内环SP0初次跟踪y0，减温门保持。2013-11-29公司
		}
		else{//内环手动
			if(MOD[modxh]==out_loop_control)SP[nsp0[i]]=aipoint[ny0[i]].av;
			e0_1[i]=e0[i];
		    ud0_1[i]=0.0;
		    cont0[i]=0;
			cont_zn[i]=-10*fw_cycle;
		}
	}
    
	//计算AO输出、限幅及保护
	for(i=0;i<2;i++){
		if(auto_flag==sd[i] && 0==first_call_con_1){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].av+0.7*looppara[iloop].fDifferFw) && du0[i]>0.0)du0[i]=0.0;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].av-0.7*looppara[iloop].fDifferFw) && du0[i]<0.0)du0[i]=0.0;
			
			aopoint[nao[i]].av=aopoint[nao[i]].av+du0[i];
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].fRunLow);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].fRunHigh);

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du0[i];
			    if(aipoint[nfw[i]].av<aipoint[nfw[i]].fRunLow   && zxq->fdao[nao[i]]<-0.000001)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>aipoint[nfw[i]].fRunHigh  && zxq->fdao[nao[i]]> 0.000001)zxq->fdao[nao[i]]=0.0;
			}
			
			//减温门控制关不严，强制关
			if(aipoint[nfw[i]].av>0.1 && aipoint[nfw[i]].av<1.5 && (e1+e0[i])>5.0 && e1>0.5 && e0[i]>0.5 && 0==cont_sc1[i] && 0==cont_sc2[i]){
				if(zxq->zxqdd[nao[i]])          {zxq->fdao[nao[i]] =3.0;cont_sc1[i]=10;}
				else if(aopoint[nao[i]].av<0.01){aopoint[nao[i]].av=3.0;cont_sc1[i]=10;}
			}
			if(1==cont_sc1[i] && 0==cont_sc2[i]){
				if(zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=-10.0;
				else                  aopoint[nao[i]].av=0.0; 
				cont_sc2[i]=120;
			}
		}

		//AO保护切手动：AO算错、卡塞
		cont_ao_ks[i]=0;
		if(auto_flag==sd[i] && 0==first_call_con_1 && 0==pid_test[i] && 0==pid_test[2]){
			//计算阀门卡塞:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
			k=(short)min(61,(fw_his_time-1));
			for(j=0;j<k;j++){
				if((ao_his[i][j]-fw_his[i][j])> 5.0 && fabs(fw_his[i][j]-fw_his[i][k])<1.5)cont_ao_ks[i]++; //开卡塞计时
			    if((ao_his[i][j]-fw_his[i][j])<-5.0 && fabs(fw_his[i][j]-fw_his[i][k])<1.5)cont_ao_ks[i]--; //关卡塞计时
		    }
			
			if(k==cont_ao_ks[i] || -k==cont_ao_ks[i]){//阀门卡塞，切手动，AO跟踪阀位
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=25;
				aopoint[nao[i]].av=aipoint[nfw[i]].av;
			}
			else if(fabs(aopoint[nao[i]].av-ao_his[i][0])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=26;
				aopoint[nao[i]].av=ao_his[i][0];
			}
		}
		MA[nma[i]]=sd[i];
	}
 	
	//计算减温水负荷率jws_fh：手动=50，自动根据减温门开度、主汽温度计算，>95给粉机转速不再增加（在给粉回路完成）。
	jws_fh=0.0;
	for(i=0;i<2;i++){
		jws_fh_i=0.0;
		if(auto_flag==sd[i]){
			aa=min(90.0,aipoint[nfw[i]].fRunHigh);
			jws_fh_i=min(100.0,100*aopoint[nao[i]].av/aa);
			if(e1<0.0)jws_fh_i=jws_fh_i-3.0*e1;
		}
		jws_fh=jws_fh+jws_fh_i;
	}
	if(zd_num)jws_fh=jws_fh/(float)zd_num;
	jws_fh=max(0.0,jws_fh);
	jws_fh=min(110.0,jws_fh);
	if(aipoint[ny1].av>aipoint[ny1].fRunHigh)jws_fh=120.0;
	jws_fh=min(120.0,jws_fh);
    if((short)xz[xz_xh].xz[28]!=1)jws_fh=50.0;   

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		ProcessValue[1][0]=e1;
	    ProcessValue[1][1]=de1;
		ProcessValue[1][2]=du1;
		ProcessValue[1][3]=cont_zt;
		ProcessValue[1][6]=pidloop[pid_loop[controler0[0]]].pid[0]*kp0_xs[0];
		ProcessValue[1][7]=controler0[0];
		ProcessValue[1][8]=cont_top;
        i=(short)xz[xz_xh].xz[29];
		if(i==0 || i==1){
			ProcessValue[1][4]=det_fw_max[i];    
		    ProcessValue[1][5]=cont_ao_ks[i];
	    	ProcessValue[1][9]=cont_zn[i];

			ProcessValue[0][0]=e0[i];
		    ProcessValue[0][1]=de0[i];
		    ProcessValue[0][2]=du0[i];
		    ProcessValue[0][3]=cont0[i];
		    ProcessValue[0][4]=fw_h_cs[i];
		    ProcessValue[0][5]=fw_l_cs[i];
		    ProcessValue[0][9]=zn_xs[i];
		}
		ProcessValue[0][6]=pidloop[pid_loop[controler0[1]]].pid[0]*kp0_xs[1];
		ProcessValue[0][7]=controler0[1];
		ProcessValue[0][8]=ao_top_num;
	    
		
	    
		if(3 ==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=fb1;               ProcessValue[0][9]=fb0[0]+fb0[1];}
		if(4 ==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=alfa[0];           ProcessValue[0][9]=alfa[1];}
		if(5 ==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=sd[0];             ProcessValue[0][9]=sd[1];}
		if(6 ==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=aopoint[nao[0]].av;ProcessValue[0][9]=aopoint[nao[1]].av;}
		if(7 ==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=y0_aver;           ProcessValue[0][9]=y0_aver_1;}
		if(9 ==(short)xz[xz_xh].xz[29]){ProcessValue[0][2]=zxq->fdao[nao[0]]; ProcessValue[0][3]=zxq->fdao[nao[1]];}
		k=(short)xz[xz_xh].xz[29]-10;
		if(0==k || 1==k){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=ao_his[k][3*i];
		        ProcessValue[0][i]=fw_his[k][3*i];
			}
		}
		if(12==(short)xz[xz_xh].xz[29]) for(i=0;i<3;i++)ProcessValue[0][i]=pid_test[i];
		if(20==(short)xz[xz_xh].xz[29]) ProcessValue[0][8]=fw_cycle;
		if(21==(short)xz[xz_xh].xz[29]){ProcessValue[1][9]=cont0[1];         ProcessValue[0][9]=cont0[0];}
		if(22==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][8]=cont_sc1[0];ProcessValue[1][8]=cont_sc2[0];
			ProcessValue[0][9]=cont_sc1[1];ProcessValue[1][9]=cont_sc2[1];
		}
	}
	
	//存储历史数据
	cont_zt_1=cont_zt;
	y0_aver_1=y0_aver;
	for(i=0;i<2;i++){
		for(j=fw_his_time-1;j>0;j--){
			fw_his[i][j]=fw_his[i][j-1];
			ao_his[i][j]=ao_his[i][j-1];
	        fw_aver_his[i][j]=fw_aver_his[i][j-1];
		}
	}

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
