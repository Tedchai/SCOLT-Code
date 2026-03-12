/**************************** con_jfm.c *********************************************/
/*
   调节燃尽风门开度，控制NOX；
   程序原理：根据NOX偏差，计算风门AO开度增量du → 计算各个AO。
   (1)自动联锁：    送风、引风门手动 → 该回路手动。
   (2)引机出力限制：引风门开度到上限 → 风门不开。
   (3)前馈：内环补偿[0/1]—备用;外环补偿[0]——#1排粉机入口压力;[1]——#2排粉机入口压力;
   (4)风门运行限：操作员站设定各风门的运行下限，根据各风门的运行区间计算其调节过程时的增量分配系数alfa；
   (5)风门开度AO初始化：回路初次投自动、风门上限、下限改变，30秒钟计算一次。
*/
#include "proj.h"
void con_rjfm(const short iloop,const short nao_num)
{
	static float y0_his[1000],y0_aver_his[1000],fb0_1[2],fb1_1[2],ao_1[24],fw_l_1[24],fw_h_1[24];
	static short cont=0,cont_fm=0,cont_txfc,all_ao_ma_1[10],zd_num_1,cont_fw_erro[24],cont_fmks[24],y0_erro_cont,ifb0_1[2],ifb1_1[2];
	float  e0,de0,du,aa,bb,fb[2],alfa[24],fm_run_h;
	short  i,j,k,zd_num,layer_num,per_layer_num,zd_num_min,rjf_loop_auto,rjfm_top_num;
	short  nao[24],nfw[24],nma[24],sd[24],ny[2],nsp[2],fz_loop0,xz_xh,ids_xh;
	short  nma_all_ao,nai_y0_aver;

	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	//数组初始化
	for(i=0;i<24;i++){alfa[i]=1.0;sd[i]=0;nao[i]=-1;nfw[i]=-1;nma[i]=-1;}
	
	//计算内、外环控制器、被控量AI点及其设定值等序号
	fz_loop0=loop[iloop].nfzloop[0];                      if(fz_loop0 < 0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无FZ控制器
	if(nao_num>24 || nao_num<4)                                           {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数>20或为零（防止内存溢出）
	ny[0]=loop[iloop].ny0;                    if(ny[0]<0 || ny[0]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	nsp[0]=aipoint[ny[0]].nSPPacketOffset;  if(nsp[0]<0 || nsp[0]>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	xz_xh=loop[iloop].nxz;                  if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;             if(ids_xh<0  ||  ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号
	
	per_layer_num=(short)max(1.0,xz[xz_xh].xz[1]);
    layer_num=nao_num/per_layer_num;

	fm_run_h=xz[xz_xh].xz[14];//二次风门允许最大值
	
	//各分二次风门AO点
	for(i=0;i<layer_num;i++){
		for(j=0;j<4;j++){
			k=j+4*i;
			nao[k]=ids[ids_xh].PointID[i]+j;if(type_ao != ids[ids_xh].PointType[i] || nao[k]<0 || nao[k]>=ao_num){loop[iloop].wCutWarn=100+i;loop_call[iloop]=0;return;}//ids[i]错
		}
	}
	
	nai_y0_aver=ids[ids_xh].PointID[16];if(type_ai!=ids[ids_xh].PointType[16] || nai_y0_aver<0 || nai_y0_aver>=ai_num){loop[iloop].wCutWarn=116; loop_call[iloop]=0;return;}
	aipoint[nai_y0_aver].nRet=aipoint[ny[0]].nRet;


	//全部操作器MA设置AO点
	j=ids[ids_xh].PointID[19];   if(type_ao != ids[ids_xh].PointType[19] || j<0 || j>=ao_num){ loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}//全部操作器MA设置AO点
	nma_all_ao=aopoint[j].nMAPacketOffset;             if(nma_all_ao<0 || nma_all_ao>=ma_num){ loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}//所有AO点MA控制
	if(0==loop_call_1[iloop])MA[nma_all_ao]=manu_flag;//本控制回路初次调用，切手动并初始化

	aa=0.0;zd_num=0;
	for(i=0;i<nao_num;i++){
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化

		if(auto_flag==MA[nma[i]])zd_num++;

		if(aipoint[nfw[i]].nRet!=0)cont_fw_erro[i]++;
		else                       cont_fw_erro[i]=0;
		if(cont_fw_erro[i]>100)    cont_fw_erro[i]=100;

		aa=aa+aopoint[nao[i]].av;
	}
	//全部燃尽风门AO均值AI点
	j=ids[ids_xh].PointID[18];
	if(type_ai == ids[ids_xh].PointType[18] && j>=0 && j<ai_num){aipoint[j].av=aa/nao_num; aipoint[j].nRet=0;}

	zd_num_min=(short)max(1,0.5*nao_num);

	if(aipoint[ny[0]].nRet!=0)y0_erro_cont++;
	else                      y0_erro_cont=0;
	if(y0_erro_cont>100)      y0_erro_cont=100;

	if(cont>0)   cont--;
	if(cont_fm>0)cont_fm--;
	if(cont_txfc>0)cont_txfc--;
	
	//计算内环输出补偿:送风门AO补偿
	fb[0]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
	        if(ifb0_1[i]!=j)fb0_1[i]=aipoint[j].av;//初次加入阻尼，无扰
			aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<15.0 && 0==aipoint[j].nRet)fb[0]=fb[0]+aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
		ifb0_1[i]=j;
	}

	//计算外环输出补偿：排粉机入口压力前馈补偿，信号非突变，制粉系统启停时。
	fb[1]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
	        if(ifb1_1[i]!=j)fb1_1[i]=aipoint[j].av;//初次加入阻尼，无扰
			if(pfjdl_his[i][0]>5.0)aa=aipoint[j].av-fb1_1[i];//排粉机运行，前馈补偿有效
			else                   aa=0.0;                   //排粉机停止，取消前馈补偿
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.2 && zhifxt_qti[i]!=0 && 0==aipoint[j].nRet)fb[1]=fb[1]+aa*looppara[iloop].fb1[i];
			fb1_1[i]=aipoint[j].av;
		}
		else fb1_1[i]=0.0;
		ifb1_1[i]=j;
	}

	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(i=0;i<1000;i++){
			y0_his[i]=aipoint[ny[0]].av;
			y0_aver_his[i]=aipoint[ny[0]].av;
		}

		//建立分风门初始数据
		for(i=0;i<nao_num;i++){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，AO跟踪阀位
			zxq->fdao[nao[i]]=0.0;
			cont_fmks[i]=0;
			cont_fw_erro[i]=0;
	    	ao_1[i]=aopoint[nao[i]].av;
            fw_l_1[i]=ai_run_l[nfw[i]];
            fw_h_1[i]=ai_run_h[nfw[i]];
		}

		//存储分风门全部投自动的MA
		for(i=0;i<10;i++)all_ao_ma_1[i]=MA[nma_all_ao];
		zd_num_1=zd_num;

        y0_erro_cont=0;
		cont=2;
		cont_fm=(short)max(xz[xz_xh].xz[4],5);//脉冲控制执行器fdao赋值周期
		aipoint[nai_y0_aver].av=aipoint[ny[0]].av;
		cont_txfc=0;
		return;
	}


	//SCR反吹判断，停止调节
	j=ids[ids_xh].PointID[8];
	if(type_di == ids[ids_xh].PointType[8] && j>=0 && j<di_num){
		if(dipoint[j].dv==(short)xz[xz_xh].xz[9])cont_txfc=(short)xz[xz_xh].xz[0]+60;//SCR反吹，延时调节
	}
	else{
		if(aipoint[ny[0]].av>aipoint[ny[0]].fRunHigh || aipoint[ny[0]].av<aipoint[ny[0]].fRunLow)cont_txfc=(short)xz[xz_xh].xz[0]+60;//反吹y0变化大，延时调节
	}

	//计算y0时间平均值
	j=(short)min(xz[xz_xh].xz[0],999);if(j<0)j=1;
	aa=0.0;
	for(i=0;i<j;i++)aa=aa+y0_his[i];
	y0_aver_his[0]=aa/(float)j;
	aipoint[nai_y0_aver].av=y0_aver_his[0];

	e0=SP[nsp[0]]-aipoint[nai_y0_aver].av;
	de0=-(y0_aver_his[0]-y0_aver_his[30]);

	//操作总开关MA，所有分风门投（切）自动
	if(manu_flag==all_ao_ma_1[1] && auto_flag==MA[nma_all_ao] && zd_num<zd_num_min) for(i=0;i<nao_num;i++)MA[nma[i]]=auto_flag;//分二次风门全投自动
	if(auto_flag==all_ao_ma_1[1] && manu_flag==MA[nma_all_ao])                      for(i=0;i<nao_num;i++)MA[nma[i]]=manu_flag;//分二次风门全切手动
	for(i=0;i<nao_num;i++)sd[i]=MA[nma[i]];


    //分风门卡塞计时
	for(i=0;i<nao_num;i++){
		if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw)cont_fmks[i]++;     
		else cont_fmks[i]=0;
        if(aopoint[nao[i]].av>95.0 && aipoint[nfw[i]].av>95.0)cont_fmks[i]=0;
        if(cont_fmks[i]>9999)cont_fmks[i]=9999;
	}

	//计算风门手自动
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;
			if(cont_fw_erro[i]>10){//阀位故障：阀位信号通信返回值连续10次≠0
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(cont_fmks[i]>=(short)xz[xz_xh].xz[13]){//阀门卡塞
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=25;
			}
			if((y0_erro_cont>10 || -56==aipoint[ny[0]].nRet) && 0==cont_txfc){//内环信号y0故障
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=30;
			}
			if(first_call_con_1<2 && (short)xz[xz_xh].xz[28]==1){//引风联锁切手动
				j=ids[ids_xh].PointID[6];
				if(type_di == ids[ids_xh].PointType[6] && j>=0 && j<di_num){//燃尽风与引风不在一个dpu站，引风自动标志由DI点站间传送
					if(0==dipoint[j].dv){
						sd[i]=manu_flag;
						loop[iloop].wCutWarn=61;
					}
				}
				else{
					if(0==yf_loop_auto){
						sd[i]=manu_flag;
						loop[iloop].wCutWarn=61;
					}
				}
			}
		}
		if(auto_flag==sd[i])zd_num++;
	}

	//计算回路手自动
	if(zd_num>=zd_num_min)rjf_loop_auto=auto_flag;
	else{
		rjf_loop_auto=manu_flag;
	    if(auto_flag==MA[nma_all_ao] && zd_num>0 && 0==loop[iloop].wCutWarn){
			for(i=0;i<nao_num;i++)sd[i]=manu_flag;
            loop[iloop].wCutWarn=28;
		}
	}
    zd_num=0;
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i])zd_num++;
	
	//计算各风门的运行上、下限
	aa=max(10.0,xz[xz_xh].xz[6]);//风门上下限最小距离
	bb=fm_run_h-aa;              //风门下限最大值。
	for(i=0;i<nao_num;i++){
		if(fabs(ai_run_l[nfw[i]]-fw_l_1[i])>0.01)ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+aa));
	    if(fabs(ai_run_h[nfw[i]]-fw_h_1[i])>0.01)ai_run_l[nfw[i]]=min(ai_run_l[nfw[i]],(ai_run_h[nfw[i]]-aa));
		if(ai_run_h[nfw[i]]>aipoint[nfw[i]].fLimitHigh){
			ai_run_h[nfw[i]]=aipoint[nfw[i]].fLimitHigh;
			ai_run_l[nfw[i]]=min(ai_run_l[nfw[i]],(ai_run_h[nfw[i]]-aa));
		}
		if(ai_run_l[nfw[i]]<aipoint[nfw[i]].fLimitLow){
			ai_run_l[nfw[i]]=aipoint[nfw[i]].fLimitLow;
			ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+aa));
		}
	}

	//计算分二次风门到限
	rjfm_top_num=0;
	if(auto_flag==rjf_loop_auto){
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				if(     aopoint[nao[i]].av>(ai_run_h[nfw[i]]-0.1))rjfm_top_num++;
				else if(aopoint[nao[i]].av<(ai_run_l[nfw[i]]+0.1))rjfm_top_num--;
			}
		}
	}

	//计算分风门分配系数：alfa[0-23]
	aa=0.0;bb=0.0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i])aa=aa+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
		bb=bb+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
	}
	
	for(i=0;i<nao_num;i++){
		if(bb>0.01)alfa[i]=nao_num*(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/bb;
		if(auto_flag==rjf_loop_auto){
			if(aa>0.01 && auto_flag==sd[i])alfa[i]=zd_num*(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/aa;
		    else                           alfa[i]=0.0;
		}
	}

	
	//自动模拟实验，AO到限，改变SP值，重复运行
	k=0;
	if(auto_flag==rjf_loop_auto && rjfm_top_num==-zd_num)k=-1;
	if(auto_flag==rjf_loop_auto && rjfm_top_num== zd_num)k= 1;
	aa=(fzloop[fz_loop0].fzst[0]+fzloop[fz_loop0].fzst[1])/2.0;
	aa=min(aa,0.5*looppara[iloop].fDifferInner);
	if(auto_test>=1 && auto_flag==rjf_loop_auto){
		if(    -1==k)SP[nsp[0]]=aipoint[ny[0]].av-aa;
		else if(1==k)SP[nsp[0]]=aipoint[ny[0]].av+aa;
	}

	//控制循环体
	du=0.0;
	if(auto_flag==rjf_loop_auto){ //回路为自动状态
		if(0==cont){
			du=fuzzy(fz_loop0, e0, de0);
		    if(fabs(du)>0.00001)cont=(short)max(1,fzloop[fz_loop0].fzst[8]);
		    else                cont=1;
		}
		du=du+fb[0]+fb[1];
		if(du>0.0){//开限制；
			j=ids[ids_xh].PointID[7];
			if(type_di == ids[ids_xh].PointType[7] && j>=0 && j<di_num){//若燃尽风回路不在#1dpu，燃尽风开限制由DI点站间传送
				if(1==dipoint[j].dv){du=0.0;cont=1;}
			}
			else{
				if(P2_state<0 || ecfm_low_yd<5.0 || yf_fh>95.0 || Ps_state>=3){du=0.0;cont=1;}
			}
		}
		if(cont_txfc>0){du=0.0;cont=1;}//脱硝反吹，停止调节
	}
	else{ //手动控制状态
		du=0.0;
		cont=0;				
	}

	//风门AO初始化：
	if(auto_flag==rjf_loop_auto && 1==(short)xz[xz_xh].xz[26]){
		aa=0.0;bb=0.0;
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				aa=aa+fabs(ai_run_l[nfw[i]]-fw_l_1[i])+fabs(ai_run_h[nfw[i]]-fw_h_1[i]);
			    bb=bb+aopoint[nao[i]].av-ai_run_l[nfw[i]];
			}
		}
	    if(1==first_call_con_1 || aa>0.01 || zd_num>zd_num_1){
			for(i=0;i<nao_num;i++)	if(auto_flag==sd[i])aopoint[nao[i]].av=ai_run_l[nfw[i]]+alfa[i]*bb/zd_num;
		}
	}

	//计算风门控制输出（增量）
	if(auto_flag==rjf_loop_auto && 0==first_call_con_1){
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				aopoint[nao[i]].av=aopoint[nao[i]].av+du*alfa[i];
			    aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
			    aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);
		    
			    //脉冲控制输出
			    bb=aopoint[nao[i]].av-aipoint[nfw[i]].av;
			    if(     fabs(bb)>15.0)bb=0.6*bb;
			    else if(fabs(bb)>10.0)bb=0.5*bb;
			    else if(fabs(bb)>5.0 )bb=0.4*bb;
			    else if(fabs(bb)>2.0 )bb=0.3*bb;
			    else if(fabs(bb)>1.0 )bb=0.2*bb;
	     	    bb=max(bb,-10.0);bb=min(bb,10.0);
			    if(fabs(bb)>xz[xz_xh].xz[5] && !cont_fm){
					zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+bb;
	                if(aipoint[nfw[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao[i]]<0.0)zxq->fdao[nao[i]]=0.0;
				    if(aipoint[nfw[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao[i]]>0.0)zxq->fdao[nao[i]]=0.0;
			    }
			}
		}
	}

	//AO计算错，|ao-ao_1|过大，切手动
	aa=0.0;
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i])aa=aa+aopoint[nao[i]].av-ao_1[i];
	aa=aa/(float)zd_num;
	if(zd_num>=zd_num_min){
       	if(fabs(aa)>looppara[iloop].fDifferFw){//AO变化过大
       		loop[iloop].wCutWarn=26;
	       	for(i=0;i<nao_num;i++){
       			aopoint[nao[i]].av=ao_1[i];
	     		zxq->fdao[nao[i]]=0.0;
				sd[i]=manu_flag;
			}
			zd_num=0;
			rjf_loop_auto=0;
		}
	}

	//燃尽风门对二次风门的前馈计算
	j=ids[ids_xh].PointID[17];
	if(type_ai == ids[ids_xh].PointType[17] && j>=0 && j<ai_num){
		bb=max(50.0,xz[xz_xh].xz[12]);bb=min(100.0,bb);
		aa=0.0;
	    for(i=0;i<nao_num;i++){
			if(aopoint[nao[i]].av>bb)aa=aa+bb+(aopoint[nao[i]].av-bb)*bb/aopoint[nao[i]].av;//风门饱和非线性
		    else                     aa=aa+aopoint[nao[i]].av;
	    }
		aipoint[j].av=aa/nao_num;
		aipoint[j].nRet=0;
	}

	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		for(j=0;j<10;j++){
			ProcessValue[1][j]=0.0;
			ProcessValue[0][j]=0.0;
		}

		ProcessValue[1][0]=yf_fh;
		ProcessValue[1][1]=y0_his[0]-y0_his[1];
		ProcessValue[1][2]=Ps_state;
		ProcessValue[1][3]=cont_fm;
	
		j=0;
		for(i=0;i<nao_num;i++)j=max(j,cont_fmks[i]);
		ProcessValue[1][4]=j; //阀门卡塞计时
		
		ProcessValue[1][5]=zhifxt_run_num;
		ProcessValue[1][6]=zd_num;	
		ProcessValue[1][7]=rjfm_top_num;
		ProcessValue[1][8]=ecfm_low_yd;
		ProcessValue[1][9]=fb[1];

		ProcessValue[0][0]=e0;
		ProcessValue[0][1]=de0;
		ProcessValue[0][2]=du;
		ProcessValue[0][3]=cont;
		ProcessValue[0][4]=cont_txfc;
		ProcessValue[0][5]=aopoint[nao[0]].av;
		if(nao_num>=8) ProcessValue[0][6]=aopoint[nao[4]].av;
	    if(nao_num>=12)ProcessValue[0][7]=aopoint[nao[8]].av;
		ProcessValue[0][8]=P2_state;
		ProcessValue[0][9]=fb[0];
		
		if(9==(short)xz[xz_xh].xz[29]){//显示alfa
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa[10+i];
				ProcessValue[0][i]=alfa[i];  
			}
		}
		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[0][i]=nao[i];
				ProcessValue[1][i]=nao[10+i];
			}
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[0][i]=y0_his[3*i];
				ProcessValue[1][i]=y0_his[30+3*i];
			}
		}
		if(12==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[0][i]=y0_aver_his[3*i];
				ProcessValue[1][i]=y0_aver_his[30+3*i];
			}
		}
		if(14==(short)xz[xz_xh].xz[29]){//显示阀位运行限
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ai_run_h[nfw[i]];
				ProcessValue[0][i]=ai_run_l[nfw[i]];  
			}
		}
		if(15==(short)xz[xz_xh].xz[29]){//显示阀位运行限
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ai_run_h[nfw[10+i]];
				ProcessValue[0][i]=ai_run_l[nfw[10+i]];  
			}
		}
	}
	
	for(i=0;i<nao_num;i++){
		if(0==zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=0.0;
		else if(manu_flag==sd[i])aopoint[nao[i]].av=aipoint[nfw[i]].av;//脉冲控制，手动，AO跟踪阀位
		MA[nma[i]]=sd[i];
	}
	MA[nma_all_ao]=rjf_loop_auto;

    //风门数据存储
	for(i=0;i<nao_num;i++){
		ao_1[i]=aopoint[nao[i]].av;
        fw_l_1[i]=ai_run_l[nfw[i]];
        fw_h_1[i]=ai_run_h[nfw[i]];
	}
	//存储各层风门的运行上下限

	for(i=9;i>0;i--)  all_ao_ma_1[i]=all_ao_ma_1[i-1];
	all_ao_ma_1[0]=MA[nma_all_ao];
	if(!cont_fm)cont_fm=(short)max(xz[xz_xh].xz[4],5);
	zd_num_1=zd_num;

	for(i=999;i>0;i--){
		y0_his[i]=y0_his[i-1];
		y0_aver_his[i]=y0_aver_his[i-1];
	}
	y0_his[0]=aipoint[ny[0]].av;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];

}

