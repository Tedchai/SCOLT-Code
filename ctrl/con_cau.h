/**************************************  con_cau.h ***************************/
//控制程序所需的宏定义
#ifndef concau_H
#define concau_H

/*********************************************************/
/*		定义控制回路类型                                 */
/*********************************************************/
#define Loop_one        1  //单回路
#define Loop_two        2  //双回路
#define Loop_cau        3  //特殊计算
#define Loop_jws2       4  //二减协调      
#define Loop_mgyl       5  //负荷协调     
#define Loop_gf         6  //给粉
#define Loop_yf         7  //煤粉炉引风      
#define Loop_sf         8  //煤粉炉送风      
#define Loop_sf2        9  //煤粉炉二次风      
#define Loop_tx        10  //脱硝      
#define Loop_cysw      11  //除氧器      
#define Loop_msf       12  //磨送风      
#define Loop_mgm       13  //磨给煤      
#define Loop_pfj       14  //排粉机      
#define Loop_rjf       15  //燃尽风      
#define Loop_dgs       16  //倒给水      
#define Loop_17        17  //给水泵     
#define Loop_msjw      18  //面式减温     
#define Loop_19        19  //复杂回路19     

#define Loop_lgm       20  //流化床炉给煤
#define Loop_lyf       21  //流化床炉引风      
#define Loop_lsf1      22  //流化床一次风     
#define Loop_lsf2      23  //流化床二次风      
#define Loop_lsf       24  //流化床炉送风     
#define Loop_25        25  //复杂回路25     
#define Loop_26        26  //复杂回路26     
#define Loop_27        27  //复杂回路27     
#define Loop_28        28  //复杂回路28     
#define Loop_29        29  //复杂回路29     

#define Loop_30        30  //复杂回路30   
#define Loop_31        31  //复杂回路31     
    
/*********************************************************/
/*		定义回路基本特性                                 */
/*********************************************************/
#define detai_fb       0.30  //AI信号变化率限制

#define manu_flag         0  //手动标志 
#define auto_flag         1  //自动标志

#define AO_tb_mod         0 //两个AO同步动作
#define AO_kd_mod         1 //两个AO分步动作，开度平衡
#define AO_dl_mod         2 //两个AO分步动作，电流平衡
#define AO_1m2s_mod       3 //两个AO分别动作，#1主调，#2辅调
#define AO_2m1s_mod       4 //两个AO分别动作，#2主调，#1辅调
#define AO_jien_mod       5 //两个AO为风门、变频节能模式

#define Linear            1 //线性控制
#define Nonlinear         0 //非线性控制

#define no_controler     -1  //回路组态未选控制器
#define pid_controler     0  //PID控制
#define fz_controler      1  //Fuzzy控制

#define out_loop_control  0 //外环控制模式，在loop2.c中调用
#define in_loop_control   1 //内环控制模式，在loop2.c中调用
#define sp_cau_mod        2 //“给定计算”模式

//以下:燃烧控制所需的宏定义
#define dq_his_time     200 //主汽流量历史数据记录长度
#define o2_his_time     600 //烟气氧量历史数据记录长度
#define fw_his_time    1800 //阀位反馈历史数据记录长度
#define loop2_num        10 //loop2回路个数
#define zhfxt_his_time 4000 //磨煤机历史数据记录长度
#define zhfxt_qt_time  3000 //制粉系统启停时间
#define zhfxt_stop_time 300 //停磨后关排入门时间
#define zhfxt_start_time 1200//一键启磨时间

#define gf_zhuqll_mod     0 //给粉回路 主汽流量模式
#define gf_zhuqyl_mod     1 //给粉回路 主汽压力模式
#define gf_mugyl_mod      2 //给粉回路 母管压力主模式
#define gf_mugyl_modf     3 //给粉回路 母管压力副模式

#define rjfm_ctrl_mod     1 //燃尽风门开度控制模式
#define ecfm_ctrl_mod     2 //二次风门开度控制模式
#define ailb_time         9 //控制程序用的ai数据滤波历史数据长度，取值为奇数，可滤掉(ailb_time-1)/2个坏数据
#define ailb_num          5 //控制程序用的ai数据滤波点数

#define fbwr_limit       50 //母管压力控制程序传递外扰前馈量时AO/AI门槛，AO/AI：-200 - +200

#define gfj_num          20 //给粉机最大数目，根据具体项目确定

extern short gf_loop_auto,sf_loop_auto,sf2_loop_auto,yf_loop_auto,gf_control_mod;
extern short dcs_test_time,dcs_state,auto_test,auto_test_1,fsss,fsss_1;//DCS状态
extern short cont_wr,wr_dy_time,cont_cp,cont_sfgz_gf1,cont_sfgz_gf2,cont_dgs,cont_sfzn,sfdl_gz;
extern short zhifxt_type,zhifxt_num,zhifxt_run_num,zhifxt_qti[2],zhifxt_qt,gmj_dmi[4],gmj_dm,mo_dm_sfzt1;
extern short sf_p1_flag,yf_top_flag,sf_top_flag,sf2_top_flag,Ps_state,O2_state,P2_state,P1_state,zhixt_df_mod,stop_sf_fbto_yf;
extern short con_mgyl_call,con_gf_call,con_sf_call,con_yf_call,con_sf2_call,loop_call[loop_num],loop_call_1[loop_num];

extern float yf_fh,sf_fh,syj_fh,sf2_fh,jws_fh,du_sf2,ecfm_low_yd,ctrl_jc[100],pfjdl_his[2][o2_his_time],sp_ecfy;
extern float pz_time_aver,P2_l_top,sp_p2_m,xz1_1;

//制粉系统:nao_zfxt[0-9]：0磨入温、1磨入热、2磨入冷、3磨入再、4磨给煤、5排入乏气、6排入变频、7磨入混合
//磨送风、磨给煤nao[0-9]：同上
extern short con_msf_call[2],msf_loop_auto[2];
extern short pfj_df_ys[2],fqdwf_over[2],wfdfq_over[2],wfm_top[2],rfm_top[2],lfm_top[2],zxhm_top[2],prfqm_top[2],prwfm_top[2],mrhhm_top[2];
extern short myl_state[2],mwd_state[2],cfyl_state[2],pfj_run[2],msf_loop_mod[2],mgm_loop_mod[2],nao_zfxt[2][10],nai_gml[2];
extern short cont_mmj_run[2],cont_gmj_run[2],cont_msf_zt0[2],cont_msf_zt1[2],cont_close_rfm_when_stop[2],cont_self_opt[2],myl_fz_time[2];
extern short nai_gmjdl[2],nai_prkwd[2],ndo_hhfm[2];
extern float lf_yd[2],mwd_hh[2],mwd_h[2],mwd_m[2],mwd_l[2],mwd_ll[2],mwd_cut_l[2],mwd_cut_h[2],prkmao_his[2][300];
extern float sp_myl[2],myl_his[2][zhfxt_his_time],mwd_his[2][zhfxt_his_time],mdl_his[2][zhfxt_his_time],rfm_his[2][fw_his_time];
extern float mdl_aver_his[2][zhfxt_his_time];

//流化床炉
extern short cfb_gm_state[gfj_num],cfb_dm_flag,lcwd_state;

#endif
