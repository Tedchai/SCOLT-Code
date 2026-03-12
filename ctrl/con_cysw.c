/******************************** con_cysw.c **********************************/
/* 本程序完成除氧器水位的自动控制，（1）调节除氧器进水门开度，控制除氧器水位的平均值；（2）根据除氧器水位的偏差，计算除氧器压力的给定值。
   外环：同步调节各除氧器进水门开度，控制所有除氧器水位的平均值。#1除氧器水位ny1[0]由外环引入，其它除氧器水位连续其后；
         各除氧器水位平均值点由IDS得到，值由程序计算。
   内环：根据各除氧器之间的水位偏差（最大-最小），计算对应除氧器的压力给定值。
   AO：#1除氧器AO序号由"内环ao"引入，其它ao由ids引入；同一除氧器的进水门、进气门AO共用一个MA序号。
   除氧器水位AI、除氧器压力AI、除氧器进水门开度AO在point中按除氧器序号连续排列。
   cont_wd:除氧温度超限，赋值，温度控制的单回路工作，调节水门AO控制温度，温度恢复后，该值清零。该值==0时，SP_wd=y_wd，对应温度回路不工作。
   cont_extreme:极端情况调整：（1）水位最低、温度低、水门全关；（2）水位最高、温度高、水门全开
*/
#include "proj.h"
void con_cysw(const short iloop,const short nao_num)
{
	static float e1_1[5],ud1_1[5],e0_max_1[5],ud0_max_1[5],e0_min_1[5],ud0_min_1[5],fb0_1[5][2],fb1_1[5][2];
	static float ao_his[5][10][fw_his_time],fw_his[5][10][fw_his_time],wd_his[5][10][fw_his_time],y1_his[5][10][60],y1_aver_his[5][60];
    static short cont1[5],cont0[5],cont_sw[5][10],cont_wd[5][10];           
	static short y1_erro_cont[5][10],y0_erro_cont[5][10],wd_erro_cont[5][10],fw_erro_cont[5][10],cyq_run_1[5][10];
	static short cont_y1_max[5],cont_y1_min[5],cont_y1_max_1[5],cont_y1_min_1[5],cont_extreme[5],cont_test[5],cont_aver_wd[5];
	static short ny1_max_xh[5],ny1_min_xh[5],cyq_loop_auto_1[5],ao_sm_top_num_1[5],cyq_run_num_1[5],sp0_top_1[5],zd_num_1[5];           
	float  e0_max_tmp,e0_min_tmp,e0_max,dy1_max,du0_max,e0_min,dy1_min,du0_min,e_wd[10],de_wd[10],du_sm[10],du_qm[10],e1,dy1,du1,fb0,fb1;
	float  aa,bb,cc,dd,y1_max,y1_min;
	short  ny1[10],ny0[10],pid_loop[2],fz_loop[2],nwd[10],fz_time[2],adjust_time,wd_h_num,wd_l_num;
	short  nsp1,nsp0[10],nao[10],nma[10],sd[10],nfw[10],xz_xh,ids_xh,ao_sm_top[10],nao_qm[10],ao_qm_top[10],nfw_qm[10];
	short  i,j,k,zd_num,cyq_loop_auto,cont_ao_ks[10],cy_xh,ao_sm_top_num,ny1_max_xh_tmp,ny1_min_xh_tmp;
	short  ny1_aver,nwd_aver,cyq_run_num,cyq_run[10],sd_mgyl,sd_cyszm,nsp_mgyl[2];
	
	aipoint[ai_num-1].av=100.0*iloop;
	aipoint[ai_num-1].nRet=0;
	loop_call[iloop]=1;

	for(i=0;i<10;i++){ao_sm_top[i]=0;ao_qm_top[i]=0;}

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<2;i++){
		pid_loop[i]=loop[iloop].npidloop[i];if(pid_loop[i]<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内、外环无控制器
	    fz_loop[i]=loop[iloop].nfzloop[i];  if(fz_loop[i] <0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//无fz控制器   
	    fz_time[i]=(short)max(1,fzloop[fz_loop[i]].fzst[8]);
	}
	xz_xh=loop[iloop].nxz;                         if(xz_xh<0  || xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;};//xz参数数组序号
	ids_xh=loop[iloop].nids;                     if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;};//ids参数数组序号
	if(nao_num<1 || nao_num>10)                                                 {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数
	nao[0]=loop[iloop].nao;           if(nao[0]<0 || (nao[0]+nao_num-1)>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//AO点序号
	for(i=0;i<nao_num;i++){
		nao[i]=nao[0]+i;
	    ny0[i]=loop[iloop].ny0+i;               if(ny0[i]<0  || ny0[i]>=ai_num) {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
    	ny1[i]=loop[iloop].ny1+i;               if(ny1[i]<0  || ny1[i]>=ai_num) {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	    nsp0[i]=aipoint[ny0[i]].nSPPacketOffset;if(nsp0[i]<0 || nsp0[i]>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
		
		j=ids[ids_xh].PointID[10]+i;                           if(type_do!=ids[ids_xh].PointType[10] || j<0 || j>=do_num){loop[iloop].wCutWarn=110;loop_call[iloop]=0;return;}//除氧器运行标志do点序号
		cyq_run[i]=dopoint[j].dv;//除氧器运行标志

		nwd[i]=ids[ids_xh].PointID[11]+i;    if(type_ai!=ids[ids_xh].PointType[11] || nwd[i]<0     || nwd[i]>=ai_num)    {loop[iloop].wCutWarn=111;loop_call[iloop]=0;return;}//温度AI点序号
		nao_qm[i]=ids[ids_xh].PointID[12]+i; if(type_ao!=ids[ids_xh].PointType[12] || nao_qm[i]<0  || nao_qm[i]>=ai_num) {loop[iloop].wCutWarn=112;loop_call[iloop]=0;return;}//汽门AO点序号
		nfw_qm[i]=aopoint[nao_qm[i]].nAIID;                                        if(nfw_qm[i]<0  || nfw_qm[i]>=ai_num) {loop[iloop].wCutWarn=1121;loop_call[iloop]=0;return;}//汽门AO对应阀位AI点序号
	}
	ny1_aver=ids[ids_xh].PointID[0];  if(type_ai!=ids[ids_xh].PointType[0] || ny1_aver<0 || ny1_aver>=ai_num){loop[iloop].wCutWarn=100;  loop_call[iloop]=0;return;}//水位平均值AI点序号
	nsp1=aipoint[ny1_aver].nSPPacketOffset;                                        if(nsp1<0 || nsp1>=sp_num){loop[iloop].wCutWarn=1001; loop_call[iloop]=0;return;}//外环设定值SP序号
	cy_xh=(short)xz[xz_xh].xz[0];                                                  if(cy_xh<0 || cy_xh>=5)   {loop[iloop].wCutWarn=2000; loop_call[iloop]=0;return;}//除氧组序号
	nwd_aver=ids[ids_xh].PointID[1];  if(type_ai!=ids[ids_xh].PointType[1] || nwd_aver<0 || nwd_aver>=ai_num){loop[iloop].wCutWarn=101;  loop_call[iloop]=0;return;}//温度平均值AI点序号
	
	//母管压力SP序号
	for(i=0;i<2;i++){
		nsp_mgyl[i]=-1;
		j=ids[ids_xh].PointID[i+2];
		if(type_ai==ids[ids_xh].PointType[i+2] && j>=0 && j<ai_num){
			k=aipoint[j].nSPPacketOffset;
			if(k>=0 && k<sp_num)nsp_mgyl[i]=k;
		}
	}
	if(-1==nsp_mgyl[0] && -1==nsp_mgyl[1])cont_aver_wd[cy_xh]=10;


	zd_num=0; aa=0.0;bb=0.0;cc=0.0;dd=0.0; cyq_run_num=0;
    for(i=0;i<nao_num;i++){
		nfw[i]=aopoint[nao[i]].nAIID;             if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset;   if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，  AO跟踪阀位
		else                 zxq->fdao[nao[i]]=0.0;                 //执行器非点动，脉冲输出清零 

		if(aipoint[nfw[i]].nRet!=0)   fw_erro_cont[cy_xh][i]++;
		else                          fw_erro_cont[cy_xh][i]=0;
		if(fw_erro_cont[cy_xh][i]>100)fw_erro_cont[cy_xh][i]=100;
		
		if(aipoint[ny1[i]].nRet!=0)  {y1_erro_cont[cy_xh][i]++;aipoint[ny1_aver].nRet=aipoint[ny1[i]].nRet;}
		else                          y1_erro_cont[cy_xh][i]=0;
		if(y1_erro_cont[cy_xh][i]>100)y1_erro_cont[cy_xh][i]=100;
		
		if(aipoint[ny0[i]].nRet!=0)   y0_erro_cont[cy_xh][i]++;
		else                          y0_erro_cont[cy_xh][i]=0;
		if(y0_erro_cont[cy_xh][i]>100)y0_erro_cont[cy_xh][i]=100;
		
		if(aipoint[nwd[i]].nRet!=0)   wd_erro_cont[cy_xh][i]++;
		else                          wd_erro_cont[cy_xh][i]=0;
		if(wd_erro_cont[cy_xh][i]>100)wd_erro_cont[cy_xh][i]=100;

		if(cyq_run[i]){
			cyq_run_num++;
			aa=aa+aipoint[ny1[i]].av;
			cc=cc+aipoint[nwd[i]].av;
		}
		bb=bb+aipoint[ny1[i]].av;
		dd=dd+aipoint[nwd[i]].av;

		sd[i]=MA[nma[i]];
		if(auto_flag==sd[i])zd_num++;
	}
	if(cyq_run_num>0){
		aipoint[ny1_aver].av=aa/cyq_run_num;
		aipoint[nwd_aver].av=cc/cyq_run_num;
	}
	else{
		aipoint[ny1_aver].av=bb/nao_num; 
		aipoint[nwd_aver].av=dd/nao_num;
	}
	aipoint[ny1_aver].nRet=0;
	aipoint[nwd_aver].nRet=0;
    
	if(zd_num>0 && zd_num==cyq_run_num)cyq_loop_auto=auto_flag;
	else                               cyq_loop_auto=manu_flag;

	if(cont0[cy_xh]>0)cont0[cy_xh]--;
	if(cont0[cy_xh]<0)cont0[cy_xh]++;
	if(cont1[cy_xh]>0)cont1[cy_xh]--;
	if(cont1[cy_xh]<0)cont1[cy_xh]++;
	if(cont_y1_max[cy_xh]>0)cont_y1_max[cy_xh]--;
	if(cont_y1_max[cy_xh]<0)cont_y1_max[cy_xh]++;
	if(cont_y1_min[cy_xh]>0)cont_y1_min[cy_xh]--;
	if(cont_y1_min[cy_xh]<0)cont_y1_min[cy_xh]++;
	if(cont_extreme[cy_xh]>0)cont_extreme[cy_xh]--;
	if(cont_extreme[cy_xh]<0)cont_extreme[cy_xh]++;
	if(cont_aver_wd[cy_xh]>0)cont_aver_wd[cy_xh]--;
	if(cont_aver_wd[cy_xh]<0)cont_aver_wd[cy_xh]++;
	for(i=0;i<nao_num;i++){
		if(cont_sw[cy_xh][i]>0)cont_sw[cy_xh][i]--;
		if(cont_sw[cy_xh][i]<0)cont_sw[cy_xh][i]++;
		if(cont_wd[cy_xh][i]>0)cont_wd[cy_xh][i]--;
		if(cont_wd[cy_xh][i]<0)cont_wd[cy_xh][i]++;
	}
	
	
	//计算除氧器压力、温度的运行上下限、
	ai_run_h[ny0[0]]=ai_run_l[ny0[0]]+xz[xz_xh].xz[1];
	ai_run_h[nwd_aver]=ai_run_l[nwd_aver]+xz[xz_xh].xz[2];
    for(i=0;i<nao_num;i++){
		ai_run_l[ny0[i]]=ai_run_l[ny0[0]];
		ai_run_h[ny0[i]]=ai_run_h[ny0[0]];
		ai_run_l[nwd[i]]=ai_run_l[nwd_aver];
		ai_run_h[nwd[i]]=ai_run_h[nwd_aver];
	}
	
	//水门ao到限计算
	ao_sm_top_num=0;
	for(i=0;i<nao_num;i++){
		ao_sm_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao[i]].av>(ai_run_h[nfw[i]]-0.5))ao_sm_top[i]= 1;
			if(aopoint[nao[i]].av<(ai_run_l[nfw[i]]+0.5))ao_sm_top[i]=-1;
		}
		if(ao_sm_top[i]>0)ao_sm_top_num++;
		if(ao_sm_top[i]<0)ao_sm_top_num--;
	}
	
	//汽门ao_qm到限计算
	for(i=0;i<nao_num;i++){
		ao_qm_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao_qm[i]].av>(ai_run_h[nfw_qm[i]]-0.5))ao_qm_top[i]= 1;
			if(aopoint[nao_qm[i]].av<(ai_run_l[nfw_qm[i]]+0.5))ao_qm_top[i]=-1;
		}
	}

	//温度到限计算
	wd_h_num=0;wd_l_num=0;
	for(i=0;i<nao_num;i++){
		if(cyq_run[i]){
			if(aipoint[nwd[i]].av>ai_run_h[nwd[i]])wd_h_num++;
			if(aipoint[nwd[i]].av<ai_run_l[nwd[i]])wd_l_num++;
		}
	}

	//计算除氧器的水位最高、最低序号
    adjust_time=(short)xz[xz_xh].xz[5];
	if(getfirstcall_con() || 0==loop_call_1[iloop]){cont_y1_max[cy_xh]=0;cont_y1_min[cy_xh]=0;}
	y1_max=-100000.0;y1_min=100000.0;
	if(auto_flag==cyq_loop_auto){//除氧器运行、自动
		if(0==cont_y1_max[cy_xh]){
			ny1_max_xh[cy_xh]=-1;
			for(i=0;i<nao_num;i++){
				if(y1_max<aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i] && auto_flag==sd[i]){
					y1_max=aipoint[ny1[i]].av;
					ny1_max_xh[cy_xh]=i;
				}
			}
		}
		if(0==cont_y1_min[cy_xh]){
			ny1_min_xh[cy_xh]=-1;
			for(i=0;i<nao_num;i++){
				if(y1_min>aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i] && auto_flag==sd[i]){
					y1_min=aipoint[ny1[i]].av;
				    ny1_min_xh[cy_xh]=i;
				}
			}
		}
	}
	else if(cyq_run_num>0){//除氧器运行、手动
		ny1_max_xh[cy_xh]=-1;ny1_min_xh[cy_xh]=-1;
		for(i=0;i<nao_num;i++){
			if(y1_max<aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i] && cyq_run[i]){ny1_max_xh[cy_xh]=i;y1_max=aipoint[ny1[i]].av;}
			if(y1_min>aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i] && cyq_run[i]){ny1_min_xh[cy_xh]=i;y1_min=aipoint[ny1[i]].av;}
	    }
	}
	else{//除氧器停止
		ny1_max_xh[cy_xh]=-1;ny1_min_xh[cy_xh]=-1;
		for(i=0;i<nao_num;i++){
			if(y1_max<aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i]){ny1_max_xh[cy_xh]=i;y1_max=aipoint[ny1[i]].av;}
			if(y1_min>aipoint[ny1[i]].av && 0==y1_erro_cont[cy_xh][i]){ny1_min_xh[cy_xh]=i;y1_min=aipoint[ny1[i]].av;}
	    }
	}
    y1_max=aipoint[ny1[ny1_max_xh[cy_xh]]].av;
    y1_min=aipoint[ny1[ny1_min_xh[cy_xh]]].av;

	//除氧水位偏差送OPU显示
	j=ids[ids_xh].PointID[16];
	if(type_ai==ids[ids_xh].PointType[16] && j>=0 && j<ai_num)aipoint[j].av=y1_max-y1_min;
    
	//计算内外环偏差
	if(1==cyq_run_num){//1个除氧器运行:  外环——调节进水门开度控制水位；                  内环——不调节
		for(i=0;i<nao_num;i++) if(cyq_run[i])e1=SP[nsp1]-aipoint[ny1[i]].av;
		e0_max=0.0;
		e0_min=0.0;
	}
	else{              //多个除氧器运行: 外环——同步调节进水门开度控制所有除氧器水位均值；内环——根据各个除氧器水位最大偏差，计算各个除氧器的压力给定值；
		e1=SP[nsp1]-aipoint[ny1_aver].av;
        e0_max=SP[nsp1]-y1_max;           
		e0_min=SP[nsp1]-y1_min;           
	}


	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		e1_1[cy_xh]=e1;
		ud1_1[cy_xh]=0.0;
		cont1[cy_xh]=2;

		e0_max_1[cy_xh]=e0_max;
		ud0_max_1[cy_xh]=0.0;
		e0_min_1[cy_xh]=e0_min;
		ud0_min_1[cy_xh]=0.0;
		cont_y1_max[cy_xh]=0;
		cont_y1_min[cy_xh]=0;
		cont_y1_max_1[cy_xh]=cont_y1_max[cy_xh];
		cont_y1_min_1[cy_xh]=cont_y1_min[cy_xh];

		cont0[cy_xh]=2;
		
		cyq_loop_auto_1[cy_xh]=auto_flag;
		for(i=0;i<nao_num;i++){
			for(j=0;j<fw_his_time;j++){
				ao_his[cy_xh][i][j]=aopoint[nao[i]].av;
			    fw_his[cy_xh][i][j]=aipoint[nfw[i]].av;
			    wd_his[cy_xh][i][j]=aipoint[nwd[i]].av;
			}
			fw_erro_cont[cy_xh][i]=0;
			y1_erro_cont[cy_xh][i]=0;
			y0_erro_cont[cy_xh][i]=0;
			wd_erro_cont[cy_xh][i]=0;
			cont_wd[cy_xh][i]=0;
			cont_sw[cy_xh][i]=0;
			cyq_run_1[cy_xh][i]=cyq_run[i];
		}
		
		for(j=0;j<60;j++){
			for(i=0;i<nao_num;i++)y1_his[cy_xh][i][j]=aipoint[ny1[i]].av;
			y1_aver_his[cy_xh][j]=aipoint[ny1_aver].av;
		}

        aipoint[ny1_aver].nRet=0;
        ao_sm_top_num_1[cy_xh]=0;
		cyq_run_num_1[cy_xh]=cyq_run_num;
		sp0_top_1[cy_xh]=0;
		cont_test[cy_xh]=0;
		zd_num_1[cy_xh]=zd_num;
		cont_extreme[cy_xh]=0;
		cont_aver_wd[cy_xh]=0;
		fb0_1[cy_xh][i]=0.0;
		fb1_1[cy_xh][i]=0.0;
		return;
	}
	
	//计算内环输出补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
	        if(fabs(fb0_1[cy_xh][i])<0.0001 && fabs(aipoint[j].av)>0.001)fb0_1[cy_xh][i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[cy_xh][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb0=fb0+aa*looppara[iloop].fb0[i];
			fb0_1[cy_xh][i]=aipoint[j].av;
		}
		else fb0_1[cy_xh][i]=0.0;
	}
	
	//计算外环输出补偿
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
		    if(fabs(fb1_1[cy_xh][i])<0.0001 && fabs(aipoint[j].av)>0.001)fb1_1[cy_xh][i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb1_1[cy_xh][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[cy_xh][i]=aipoint[j].av;
		}
		else fb1_1[cy_xh][i]=0.0;
	}
	
	//母管压力回路手自动状态
	sd_mgyl=0;
	for(i=0;i<2;i++){
		j=ids[ids_xh].PointID[13+i];
		if(type_ao==ids[ids_xh].PointType[13+i] && j>=0 && j<ao_num){
			k=aopoint[j].nMAPacketOffset;
			if(k>=0 && k<ma_num)sd_mgyl=sd_mgyl+MA[k];
		}
	}
	
	//除盐水总门手自动状态
	sd_cyszm=-1;
	j=ids[ids_xh].PointID[15];
	if(type_ao==ids[ids_xh].PointType[15] && j>=0 && j<ao_num){
		k=aopoint[j].nMAPacketOffset;
		if(k>=0 && k<ma_num)sd_cyszm=MA[k];
	}


	//投入/切除一个除氧器自动，则全部运行的除氧器随之投入或切除
	if(zd_num>zd_num_1[cy_xh]){
		for(i=0;i<nao_num;i++)if(1==cyq_run[i])sd[i]=auto_flag;
	}
	if(zd_num<zd_num_1[cy_xh]){
		for(i=0;i<nao_num;i++)if(1==cyq_run[i])sd[i]=manu_flag;
	}
	for(i=0;i<nao_num;i++){
		if(zd_num>0 && 1==cyq_run[i] && 0==cyq_run_1[cy_xh][i])sd[i]=auto_flag;
	}

	//计算回路手自动
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(sd[i]==auto_flag){
			j=1;
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;//执行器点动控制
			if(fw_erro_cont[cy_xh][i]>10){//阀位信号故障
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
				j=0;
			}
			else if(0==cont_wd[cy_xh][i] && 0==cont_sw[cy_xh][i]){//温度、水位正常
			    if(fabs(aipoint[nfw[i]].av-fw_his[cy_xh][i][2])>looppara[iloop].fDifferFw){//阀位信号突变
					sd[i]=manu_flag;
			        loop[iloop].wCutWarn=21;
				    j=0;
			    }
			    else if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//|AO-FW|越限
				    sd[i]=manu_flag;
	                loop[iloop].wCutWarn=22;
					aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
		        }
			}
			
			if((ai_run_h[nfw[i]]-ai_run_l[nfw[i]])<5.0){//阀位运行上限设置错误
			    sd[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}
			
			if(y0_erro_cont[cy_xh][i]>10 || -56==aipoint[ny0[i]].nRet){                    //压力信号故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			
			if(y1_erro_cont[cy_xh][i]>10 || -56==aipoint[ny1[i]].nRet){                    //水位信号故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=31;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}

			if(wd_erro_cont[cy_xh][i]>10){                    //温度信号故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=32;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			
			if(fabs(e0_max)>looppara[iloop].fDifferInner || fabs(e0_min)>looppara[iloop].fDifferInner){//e0（各除氧器之间的最大水位差）越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=33;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}

			if(fabs(e1)>looppara[iloop].fDifferOuter){        //外环e1（除氧器平均水位偏差）越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=41;
				if(1==j)aopoint[nao[i]].av=aipoint[nfw[i]].av;//阀位信号正常，AO跟踪阀位
			}
			
			if(0==cyq_run[i]){//除氧器停运，联锁切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=50;
			}
			if(0==sd_mgyl){//母管压力手动，联锁切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=51;
			}
			if(0==sd_cyszm){//除盐水总门手动，联锁切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=52;
			}
			
		}
		
		if(sd[i]==auto_flag)zd_num++;
		else{
    		SP[nsp0[i]]=aipoint[ny0[i]].av;
	    	cont_sw[cy_xh][i]=0;
	    	cont_wd[cy_xh][i]=0;
        }
	}
    if(zd_num==cyq_run_num && zd_num>0)cyq_loop_auto=auto_flag;
	else                               cyq_loop_auto=manu_flag;

	//计算内外环偏差
	if(1==cyq_run_num){//单个除氧器: 外环——调节进水门开度控制水位；                  内环——不调节
		for(i=0;i<nao_num;i++) if(cyq_run[i])e1=SP[nsp1]-aipoint[ny1[i]].av;
		e0_max=0.0;
		e0_min=0.0;
	}
	else{         //多个除氧器: 外环——同步调节进水门开度控制所有除氧器水位均值；内环——根据各个除氧器水位最大偏差，计算各个除氧器的压力给定值；
		e1=SP[nsp1]-aipoint[ny1_aver].av;
		e0_max=SP[nsp1]-y1_max;           
		e0_min=SP[nsp1]-y1_min;           
	}

	//计算水位变化率/60秒
	k=60;aa=-10000.0;bb=10000.0;
	for(i=0;i<k;i++){
		aa=max(aa,y1_aver_his[cy_xh][i]);
		bb=min(bb,y1_aver_his[cy_xh][i]);
	}
	dy1=aa-bb;
	
	aa=-10000.0;bb=10000.0;
	for(i=0;i<k;i++){
		aa=max(aa,y1_his[cy_xh][ny1_max_xh[cy_xh]][i]);
		bb=min(bb,y1_his[cy_xh][ny1_max_xh[cy_xh]][i]);
	}
	dy1_max=aa-bb;

	aa=-10000.0;bb=10000.0;
	for(i=0;i<k;i++){
		aa=max(aa,y1_his[cy_xh][ny1_min_xh[cy_xh]][i]);
		bb=min(bb,y1_his[cy_xh][ny1_min_xh[cy_xh]][i]);
	}
	dy1_min=aa-bb;

	if(0==cont_y1_max[cy_xh] && fabs(e0_max)>xz[xz_xh].xz[3] && ao_qm_top[ny1_max_xh[cy_xh]]< 1)cont_y1_max[cy_xh]=adjust_time;//水位高者，超限，汽门未到上限，调节
	if(0==cont_y1_min[cy_xh] && fabs(e0_min)>xz[xz_xh].xz[3] && ao_qm_top[ny1_min_xh[cy_xh]]>-1)cont_y1_min[cy_xh]=adjust_time;//水位低者，超限，汽门未到下限，调节
	
	if(cyq_run_num_1[cy_xh]!=cyq_run_num){cont_y1_max[cy_xh]=0;cont_y1_min[cy_xh]=0;}
	
	if(fabs(e0_max)<(0.5*xz[xz_xh].xz[3]) && dy1_max<xz[xz_xh].xz[4])cont_y1_max[cy_xh]=0;    
    if(fabs(e0_min)<(0.5*xz[xz_xh].xz[3]) && dy1_min<xz[xz_xh].xz[4])cont_y1_min[cy_xh]=0;   
 
	if(ny1_max_xh[cy_xh]==ny1_min_xh[cy_xh] && cont_y1_max[cy_xh]!=0 && cont_y1_min[cy_xh]!=0){
		if(fabs(cont_y1_max[cy_xh])>fabs(cont_y1_min[cy_xh]))cont_y1_min[cy_xh]=0;
		else                                                 cont_y1_max[cy_xh]=0;
	}

	if(cont_y1_max_1[cy_xh]<2 && adjust_time==cont_y1_max[cy_xh])e0_max_1[cy_xh]=0.0;
	if(cont_y1_min_1[cy_xh]<2 && adjust_time==cont_y1_min[cy_xh])e0_min_1[cy_xh]=0.0;

	//调解最大、最小过程中遇到新的严重超限者，重新选择最大、最小进行调节
	e0_max_tmp= 100000.0;ny1_max_xh_tmp=-1;
	e0_min_tmp=-100000.0;ny1_min_xh_tmp=-1;
	for(i=0;i<nao_num;i++){
		if(cyq_run[i]){
			aa=SP[nsp1]-aipoint[ny1[i]].av;
			if(e0_max_tmp>aa){e0_max_tmp=aa;ny1_max_xh_tmp=i;}
			if(e0_min_tmp<aa){e0_min_tmp=aa;ny1_min_xh_tmp=i;}
		}
	}
	if(ny1_max_xh_tmp>=0 && ny1_max_xh_tmp!=ny1_max_xh[cy_xh]){
		if(e0_max_tmp<(e0_max-10.0) && e0_max_tmp<-1.5*xz[xz_xh].xz[3] && ao_qm_top[ny1_max_xh_tmp]< 1)cont_y1_max[cy_xh]=0;//水位高高，重新调节最高者
	}
	if(ny1_min_xh_tmp>=0 && ny1_min_xh_tmp!=ny1_min_xh[cy_xh]){
		if(e0_min_tmp>(e0_min+10.0) && e0_min_tmp> 1.5*xz[xz_xh].xz[3] && ao_qm_top[ny1_min_xh_tmp]>-1)cont_y1_min[cy_xh]=0;//水位低低，重新调节最低者
	}

	//自动控制循环体    
	if(auto_flag==cyq_loop_auto){//回路为自动状态
		//调水门控制水位
		du1=0.0;
		if(0==cont1[cy_xh]){
			cont1[cy_xh]=(short)max(1,pidloop[pid_loop[1]].pid[4]);
			du1=pid(
			   		pidloop[pid_loop[1]].pid[0],pidloop[pid_loop[1]].pid[1],
			        pidloop[pid_loop[1]].pid[2],pidloop[pid_loop[1]].pid[3],
			        pidloop[pid_loop[1]].pid[4],pidloop[pid_loop[1]].pid[5],
			        pidloop[pid_loop[1]].pid[6],pidloop[pid_loop[1]].pid[7],
			        pidloop[pid_loop[1]].pid[8],&e1, &e1_1[cy_xh], &ud1_1[cy_xh]);
		}
		du1=du1+fb1;
        if(sd_cyszm>=0)du1=0.0;//平均水位由除盐水总门控制，本控制调节取消

		//调汽门控制水位偏差
		du0_max=0.0;du0_min=0.0;
		if(0==cont0[cy_xh]){
			cont0[cy_xh]=(short)max(1,pidloop[pid_loop[0]].pid[4]);
			aa=xz[xz_xh].xz[6]*pidloop[pid_loop[0]].pid[0];
			du0_max=pid(
			   		aa                         ,pidloop[pid_loop[0]].pid[1],
			        pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
			        pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
			        pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
			        pidloop[pid_loop[0]].pid[8],&e0_max, &e0_max_1[cy_xh], &ud0_max_1[cy_xh]);
			du0_min=pid(
			   		aa                         ,pidloop[pid_loop[0]].pid[1],
			        pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
			        pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
			        pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
			        pidloop[pid_loop[0]].pid[8],&e0_min, &e0_min_1[cy_xh], &ud0_min_1[cy_xh]);
		}
		du0_max=du0_max+fb0;
		du0_min=du0_min+fb0;
		if(0==cont_y1_max[cy_xh])du0_max=0.0;
		if(0==cont_y1_min[cy_xh])du0_min=0.0;

		//调节蒸汽母管压力给定值，控制除氧器平均温度
		if(0==cont_aver_wd[cy_xh]){
			if(aipoint[nwd_aver].av>ai_run_h[nwd_aver] || (wd_h_num>=(cyq_run_num/2) && 0==wd_l_num)){
				for(i=0;i<2;i++){
					if(nsp_mgyl[i]>=0){
						SP[nsp_mgyl[i]]=SP[nsp_mgyl[i]]-xz[xz_xh].xz[7];
						cont_aver_wd[cy_xh]=(short)xz[xz_xh].xz[8];
					}
				}
			}
			if(aipoint[nwd_aver].av<ai_run_l[nwd_aver] || (wd_l_num>=(cyq_run_num/2) && 0==wd_h_num)){
				for(i=0;i<2;i++){
					if(nsp_mgyl[i]>=0){
						SP[nsp_mgyl[i]]=SP[nsp_mgyl[i]]+xz[xz_xh].xz[7];
						cont_aver_wd[cy_xh]=-(short)xz[xz_xh].xz[8];
					}
				}
			}
		}

	}
	else{ //回路为手动控制状态
		e1_1[cy_xh]=e1;
		du1=0.0;
		ud1_1[cy_xh]=0.0;
		cont1[cy_xh]=0;

		e0_max_1[cy_xh]=e0_max;
		du0_max=0.0;
		ud0_max_1[cy_xh]=0.0;
		e0_min_1[cy_xh]=e0_min;
		du0_min=0.0;
		ud0_min_1[cy_xh]=0.0;

		cont_y1_max[cy_xh]=0;
		cont_y1_min[cy_xh]=0;
		cont_extreme[cy_xh]=0;

		cont0[cy_xh]=0;
		cont_test[cy_xh]=0;
	}

	//温度超限：配合调水门、汽门控制温度：温度高，先开水门，后关汽门；温度低，先关水门，后开汽门。
	j=(short)min(60,(fw_his_time-1));
	for(i=0;i<nao_num;i++){
		du_sm[i]=0.0;
		du_qm[i]=0.0;
		e_wd[i]=0.5*(ai_run_l[nwd[i]]+ai_run_h[nwd[i]])-aipoint[nwd[i]].av;
		de_wd[i]=-(aipoint[nwd[i]].av-wd_his[cy_xh][i][j]);
		if(auto_flag==sd[i]){
			if(0==cont_wd[cy_xh][i]){
				if(aipoint[nwd[i]].av>ai_run_h[nwd[i]]){//温度高
					if(ao_sm_top[i]<1){ //先开水门
						du_sm[i]=fuzzy(fz_loop[1],e_wd[i],de_wd[i]);
						if(fabs(du_sm[i])>0.00001)cont_wd[cy_xh][i]=fz_time[1];
					}
					else{               //后关汽门
						if(aipoint[ny1[i]].av<aipoint[ny1_aver].av){
							du_qm[i]=fuzzy(fz_loop[0],e_wd[i],de_wd[i]);
						    if(fabs(du_qm[i])>0.00001)cont_wd[cy_xh][i]=fz_time[0];
						}
					}
				}
				else if(aipoint[nwd[i]].av<ai_run_l[nwd[i]]){//温度低
					if(ao_sm_top[i]>-1){//先关水门
						du_sm[i]=fuzzy(fz_loop[1],e_wd[i],de_wd[i]);
						if(fabs(du_sm[i])>0.00001)cont_wd[cy_xh][i]=fz_time[1];
					}
					else{               //后开汽门
						if(aipoint[ny1[i]].av>aipoint[ny1_aver].av){
							du_qm[i]=fuzzy(fz_loop[0],e_wd[i],de_wd[i]);
						    if(fabs(du_qm[i])>0.00001)cont_wd[cy_xh][i]=fz_time[0];
						}
					}
				}
			}
			if(fabs(e_wd[i])<0.5*fzloop[fz_loop[0]].fzst[0] && fabs(de_wd[i])<fzloop[fz_loop[0]].fzst[5])cont_wd[cy_xh][i]=0;
		}
		else cont_wd[cy_xh][i]=0;
	}
	
	//极端情况1——水位最低、温度低、水门到下限：开其它除氧器的汽门压低水位，使该除氧器水位抬升
	j=ny1_min_xh[cy_xh];
	if(cont_y1_min[cy_xh]!=0 && du0_min<0 && aipoint[nwd[j]].av<ai_run_l[nwd[j]] && ao_sm_top[j]<0 && 0==cont_extreme[cy_xh]){
		aa=fuzzy(fz_loop[0],e_wd[j],de_wd[j]);
		if(aa>0.0001){
			for(i=0;i<nao_num;i++){
				if(aipoint[ny1[i]].av>aipoint[ny1_aver].av && ao_qm_top[i]<1 && i!=j){
					du_qm[i]=du_qm[i]+aa;
					cont_extreme[cy_xh]=2*fz_time[0];
				}
			}
		}
	}
	
	//极端情况2——水位最高、温度高、水门到上限：关其它除氧器的汽门提高水位，使该除氧器水位下降
	j=ny1_max_xh[cy_xh];
	if(cont_y1_max[cy_xh]!=0 && du0_max>0 && aipoint[nwd[j]].av>ai_run_h[nwd[j]] && ao_sm_top[j]>0 && 0==cont_extreme[cy_xh]){
		aa=fuzzy(fz_loop[0],e_wd[j],de_wd[j]);
		if(aa<-0.0001){
			for(i=0;i<nao_num;i++){
				if(aipoint[ny1[i]].av<aipoint[ny1_aver].av && ao_qm_top[i]>-1 && i!=j){
					du_qm[i]=du_qm[i]+aa;
					cont_extreme[cy_xh]=2*fz_time[0];
				}
			}
		}
	}
	
	//水位高、汽门到上限、温度不高，关水门快速降水位
	i=ny1_max_xh[cy_xh];
	if(cont_y1_max[cy_xh]!=0 && ao_qm_top[i]>0 && du0_max>0 && 0==cont_sw[cy_xh][i] && ao_sm_top[i]>-1 && aipoint[nwd[i]].av<ai_run_h[nwd[i]]){
		du_sm[i]=du_sm[i]-10.0;
        cont_sw[cy_xh][i]=120;
	}
	if(cont_sw[cy_xh][i]!=0)cont_wd[cy_xh][i]=-fz_time[1];//水门紧急调整水位后，延迟一段时间再用水门调整温度
	
	//水位低、汽门到下限、温度不低，开水门快速升水位
	i=ny1_min_xh[cy_xh];
	if(cont_y1_min[cy_xh]!=0 && ao_qm_top[i]<0 && du0_min<0 && 0==cont_sw[cy_xh][i] && ao_sm_top[i]<1 && aipoint[nwd[i]].av>ai_run_l[nwd[i]]){
		du_sm[i]=du_sm[i]+10.0;
        cont_sw[cy_xh][i]=120;
	}
	if(cont_sw[cy_xh][i]!=0)cont_wd[cy_xh][i]=fz_time[1];//水门紧急调整水位后，延迟一段时间再用水门调整温度

	if(0==cont_y1_max[cy_xh])du0_max=0.0;
	if(0==cont_y1_min[cy_xh])du0_min=0.0;

	//除氧器压力给定值修正
	if(0==first_call_con_1){
		i=ny1_max_xh[cy_xh];
		if(ao_qm_top[i]>0 && du0_max>0.0)du0_max=0.0;
		if(cont_y1_max[cy_xh]!=0)SP[nsp0[i]]=SP[nsp0[i]]+du0_max;
		else                     SP[nsp0[i]]=aipoint[ny0[i]].av;  
		
		i=ny1_min_xh[cy_xh]; 
		if(ao_qm_top[i]<0 && du0_min<0.0)du0_min=0.0;
		if(cont_y1_min[cy_xh]!=0)SP[nsp0[i]]=SP[nsp0[i]]+du0_min; 
		else                     SP[nsp0[i]]=aipoint[ny0[i]].av; 
	}


	//调节输出计算
	for(i=0;i<nao_num;i++){
		cont_ao_ks[i]=0;
		if(sd[i]==auto_flag && 0==first_call_con_1){
			aopoint[nao[i]].av=aopoint[nao[i]].av+du1;     //给水门调节水位
			aopoint[nao[i]].av=aopoint[nao[i]].av+du_sm[i];//给水门调节温度

			aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du1;
			    if(aipoint[nfw[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao[i]]<0.0)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao[i]]>0.0)zxq->fdao[nao[i]]=0.0;
			}

		    //AO保护
			//ao卡塞，切手动；阀门卡塞计时:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动，切手动,ao跟踪阀位
	    	k=(short)min(61.0,fw_his_time)-1;
			aa=10.0; bb=1.5;
		    for(j=0;j<k;j++){
			   	if((ao_his[cy_xh][i][j]-fw_his[cy_xh][i][j])> aa && fabs(fw_his[cy_xh][i][j]-fw_his[cy_xh][i][k])<bb)cont_ao_ks[i]++; //开卡塞计时
				if((ao_his[cy_xh][i][j]-fw_his[cy_xh][i][j])<-aa && fabs(fw_his[cy_xh][i][j]-fw_his[cy_xh][i][k])<bb)cont_ao_ks[i]--; //关卡塞计时
		    }
			if(k==cont_ao_ks[i] || -k==cont_ao_ks[i]){//阀门卡塞，切手动，AO跟踪阀位
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=25;
			    aopoint[nao[i]].av=aipoint[nfw[i]].av;
		    }
			
			//ao算错，切手动；5秒内AO变化大与“阀位偏差限”，切手动，ao回复原值
			for(j=0;j<5;j++){
				if(fabs(aopoint[nao[i]].av-ao_his[cy_xh][i][j])>(looppara[iloop].fDifferFw) && 0==cont_wd[cy_xh][i] && 0==cont_sw[cy_xh][i]){//AO算错，切手动，AO保持上次输出值
					sd[i]=manu_flag;
		            loop[iloop].wCutWarn=26;
			        aopoint[nao[i]].av=ao_his[cy_xh][i][j];
				}
			}


			if(i!=ny1_max_xh[cy_xh] && i!=ny1_min_xh[cy_xh]) SP[nsp0[i]]=aipoint[ny0[i]].av;  

			SP[nsp0[i]]=max(SP[nsp0[i]],ai_run_l[ny0[i]]);
			SP[nsp0[i]]=min(SP[nsp0[i]],ai_run_h[ny0[i]]);
			
			//极端情况下，调节进汽门控制温度
			aopoint[nao_qm[i]].av=aopoint[nao_qm[i]].av+du_qm[i];//汽门调节温度
			aopoint[nao_qm[i]].av=max(aopoint[nao_qm[i]].av,ai_run_l[nfw_qm[i]]);
			aopoint[nao_qm[i]].av=min(aopoint[nao_qm[i]].av,ai_run_h[nfw_qm[i]]);
		}
		MA[nma[i]]=sd[i];
	}

	//除氧压力偏差送OPU显示
	j=ids[ids_xh].PointID[17];
	if(type_ai==ids[ids_xh].PointType[17] && j>=0 && j<ai_num && 0==first_call_con_1){
		aa=0.0;bb=0.0;
		if(auto_flag==cyq_loop_auto){//除氧器运行、自动
			for(i=0;i<nao_num;i++){
				if(sd[i]==auto_flag && 0==y0_erro_cont[cy_xh][i]){
					if(aipoint[ny0[i]].av>ai_run_h[ny0[i]])aa=max(aa,(aipoint[ny0[i]].av-ai_run_h[ny0[i]]));
				    if(aipoint[ny0[i]].av<ai_run_l[ny0[i]])bb=min(bb,(aipoint[ny0[i]].av-ai_run_l[ny0[i]]));
			    }
			}
		}
	    else if(cyq_run_num>0){//除氧器运行、手动
			for(i=0;i<nao_num;i++){
				if(cyq_run[i] && 0==y0_erro_cont[cy_xh][i]){
					if(aipoint[ny0[i]].av>ai_run_h[ny0[i]])aa=max(aa,(aipoint[ny0[i]].av-ai_run_h[ny0[i]]));
				    if(aipoint[ny0[i]].av<ai_run_l[ny0[i]])bb=min(bb,(aipoint[ny0[i]].av-ai_run_l[ny0[i]]));
			    }
			}
		}
		if(fabs(aa)>fabs(bb))aipoint[j].av=aa;
		else                 aipoint[j].av=bb;
	}
	
	//除氧温度偏差送OPU显示
	j=ids[ids_xh].PointID[18];
	if(type_ai==ids[ids_xh].PointType[18] && j>=0 && j<ai_num && 0==first_call_con_1){
		aa=0.0;bb=0.0;
		if(auto_flag==cyq_loop_auto){//除氧器运行、自动
			for(i=0;i<nao_num;i++){
				if(sd[i]==auto_flag && 0==wd_erro_cont[cy_xh][i]){
					if(aipoint[nwd[i]].av>ai_run_h[nwd[i]])aa=max(aa,(aipoint[nwd[i]].av-ai_run_h[nwd[i]]));
				    if(aipoint[nwd[i]].av<ai_run_l[nwd[i]])bb=min(bb,(aipoint[nwd[i]].av-ai_run_l[nwd[i]]));
				}
			}
		}
	    else if(cyq_run_num>0){//除氧器运行、手动
			for(i=0;i<nao_num;i++){
				if(cyq_run[i] && 0==wd_erro_cont[cy_xh][i]){
					if(aipoint[nwd[i]].av>ai_run_h[nwd[i]])aa=max(aa,(aipoint[nwd[i]].av-ai_run_h[nwd[i]]));
				    if(aipoint[nwd[i]].av<ai_run_l[nwd[i]])bb=min(bb,(aipoint[nwd[i]].av-ai_run_l[nwd[i]]));
				}
			}
		}
		if(fabs(aa)>fabs(bb))aipoint[j].av=aa;
		else                 aipoint[j].av=bb;
	}


/*	
	//自动模拟实验：启动模拟实验，y0、y1、ao赋初值
	if(auto_test>=1){
		if(SP[nsp0[ny1_max_xh[cy_xh]]]>(ai_run_h[ny0[ny1_max_xh[cy_xh]]]-0.0001) && SP[nsp0[ny1_min_xh[cy_xh]]]<(ai_run_l[ny0[ny1_min_xh[cy_xh]]]+0.0001))sp0_top=1;
		else                                                                                                                                       sp0_top=0;
	}
	aa=10;
	if(auto_test_1<1 && auto_test>=1){
		for(i=0;i<nao_num;i++){
			if(8==aipoint[ny1[i]].ChannelType){//ai来自自动
				aipoint[ny1[i]].av=0.5*(ai_run_h[ny1[i]]+ai_run_l[ny1[i]]);//+0.005*i*(ai_run_h[ny1[i]]-ai_run_l[ny1[i]]);
				aipoint[ny1[i]].nRet=0;
			}
			if(8==aipoint[nfw[i]].ChannelType){//ai来自自动
				aopoint[nao[i]].av=0.5*(ai_run_h[nfw[i]]+ai_run_l[nfw[i]]);
				aipoint[nfw[i]].nRet=0;
			}
		}
		if(8==aipoint[ny1[0]].ChannelType && 8==aipoint[ny1[1]].ChannelType){
			aipoint[ny1[0]].av=aipoint[ny1[0]].av+aa;
			aipoint[ny1[1]].av=aipoint[ny1[1]].av-aa;
		}
	}
   
	//自动模拟实验：AO到限，改变SP值，重复运行  
	if(auto_test>=1 && auto_flag==cyq_loop_auto){
		if(ao_sm_top_num_1[cy_xh]!= zd_num && ao_sm_top_num== zd_num){SP[nsp1]=aipoint[ny1_aver].av-aa;e1=-aa;e1_1[cy_xh]=-aa;}
	    if(ao_sm_top_num_1[cy_xh]!=-zd_num && ao_sm_top_num==-zd_num){SP[nsp1]=aipoint[ny1_aver].av+aa;e1= aa;e1_1[cy_xh]= aa;}

		if(!sp0_top_1[cy_xh] && sp0_top){
			k=0;
			for(i=0;i<cyq_run_num;i++)if(8==aipoint[ny1[i]].ChannelType)k++;
			if(k==cyq_run_num){
				aipoint[ny1[ny1_max_xh[cy_xh]]].av=aipoint[ny1[ny1_max_xh[cy_xh]]].av-aa;
				aipoint[ny1[ny1_min_xh[cy_xh]]].av=aipoint[ny1[ny1_min_xh[cy_xh]]].av+aa;
				cont_test[cy_xh]++;if(cont_test[cy_xh]>(cyq_run_num-1))cont_test[cy_xh]=0;
				j=cont_test[cy_xh];
				aipoint[ny1[j]].av=aipoint[ny1[j]].av+aa;
				if(j<(cyq_run_num-1))aipoint[ny1[j+1]].av=aipoint[ny1[j+1]].av-aa;
				else             aipoint[ny1[0]].av  =aipoint[ny1[0]].av  -aa;
			}
			else{
				if(8==aipoint[ny1[ny1_max_xh[cy_xh]]].ChannelType)aipoint[ny1[ny1_max_xh[cy_xh]]].av=aipoint[ny1[ny1_max_xh[cy_xh]]].av-e0_max;
			    if(8==aipoint[ny1[ny1_min_xh[cy_xh]]].ChannelType)aipoint[ny1[ny1_min_xh[cy_xh]]].av=aipoint[ny1[ny1_min_xh[cy_xh]]].av+e0_min;
			}
		}
	}
*/

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
		ProcessValue[1][0]=e1;
		ProcessValue[1][1]=cont1[cy_xh];
		ProcessValue[1][2]=cont_aver_wd[cy_xh];
		ProcessValue[1][3]=wd_h_num;
		ProcessValue[1][4]=ny1_max_xh[cy_xh];
		ProcessValue[1][5]=e0_max;
		ProcessValue[1][6]=dy1_max;
		ProcessValue[1][7]=du0_max;
		ProcessValue[1][8]=SP[nsp0[ny1_max_xh[cy_xh]]];
		ProcessValue[1][9]=cont_y1_max[cy_xh];

		ProcessValue[0][0]=dy1;
		ProcessValue[0][1]=du1;
		ProcessValue[0][2]=cont_extreme[cy_xh];
		ProcessValue[0][3]=wd_l_num;
		ProcessValue[0][4]=ny1_min_xh[cy_xh];
		ProcessValue[0][5]=e0_min;
		ProcessValue[0][6]=dy1_min;
		ProcessValue[0][7]=du0_min;
		ProcessValue[0][8]=SP[nsp0[ny1_min_xh[cy_xh]]];
		ProcessValue[0][9]=cont_y1_min[cy_xh];
		
		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aipoint[ny1[i]].av;
				ProcessValue[0][i]=i;
			}
			ProcessValue[1][8]=cyq_run_num;
			ProcessValue[0][8]=zd_num;
			ProcessValue[1][9]=ny1_max_xh[cy_xh];
			ProcessValue[0][9]=ny1_min_xh[cy_xh];
		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aipoint[ny1[i]].av;
				ProcessValue[0][i]=aipoint[ny0[i]].av;
			}
		}
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aopoint[nao[i]].av;
				ProcessValue[0][i]=ao_sm_top[i];
			}
		}
		if(4==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aipoint[ny1[i]].av;
				ProcessValue[0][i]=aipoint[ny1[i]].ChannelType;
			}
		}
		if(5==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0.0;ProcessValue[0][i]=0.0;}
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aipoint[ny1[i]].av;
				ProcessValue[0][i]=aipoint[ny1[i]].ChannelType;
			}
		}
		if(6==(short)xz[xz_xh].xz[29]){
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=cont_wd[cy_xh][i];
				ProcessValue[0][i]=cont_sw[cy_xh][i];
			}
		}
		if(7==(short)xz[xz_xh].xz[29]){
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]= e_wd[i];
				ProcessValue[0][i]=de_wd[i];
			}
		}
		if(8==(short)xz[xz_xh].xz[29]){
			j=(short)min(10,nao_num);
			for(i=0;i<j;i++){
				ProcessValue[1][i]=aipoint[ny1[i]].av;
				ProcessValue[0][i]=aipoint[ny1_aver].av;
			}
			ProcessValue[1][9]=cont_extreme[cy_xh];
		}
		if(9==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][2]=ny1_max_xh_tmp;
    		ProcessValue[1][6]=e0_max_tmp;
			ProcessValue[0][2]=ny1_min_xh_tmp;
	    	ProcessValue[0][6]=e0_min_tmp;
		}
 		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_sm_top[i];
			    ProcessValue[0][i]=ao_qm_top[i];
			}
		}
    }

	//存储历史数据
	for(i=0;i<nao_num;i++){
		for(j=fw_his_time-1;j>0;j--){
			ao_his[cy_xh][i][j]=ao_his[cy_xh][i][j-1];
			fw_his[cy_xh][i][j]=fw_his[cy_xh][i][j-1];
			wd_his[cy_xh][i][j]=wd_his[cy_xh][i][j-1];
		}
		ao_his[cy_xh][i][0]=aopoint[nao[i]].av;
		fw_his[cy_xh][i][0]=aipoint[nfw[i]].av;
		wd_his[cy_xh][i][0]=aipoint[nwd[i]].av;
		cyq_run_1[cy_xh][i]=cyq_run[i];
	}
	cyq_loop_auto_1[cy_xh]=cyq_loop_auto;
	ao_sm_top_num_1[cy_xh]=ao_sm_top_num;
	cyq_run_num_1[cy_xh]=cyq_run_num;
	cont_y1_max_1[cy_xh]=cont_y1_max[cy_xh];
	cont_y1_min_1[cy_xh]=cont_y1_min[cy_xh];
	zd_num_1[cy_xh]=zd_num;
		
	for(j=59;j>0;j--){
		for(i=0;i<nao_num;i++)y1_his[cy_xh][i][j]=y1_his[cy_xh][i][j-1];		
		y1_aver_his[cy_xh][j]=y1_aver_his[cy_xh][j-1];
	}
	for(i=0;i<nao_num;i++)y1_his[cy_xh][i][0]=aipoint[ny1[i]].av;
	y1_aver_his[cy_xh][0]=aipoint[ny1_aver].av;

	//记录本控制回路是否工作
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
	aipoint[ai_num-1].nRet=0;
}
