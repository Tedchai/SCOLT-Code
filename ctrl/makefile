SHELL=/bin/ash
ctrl:	shm_ctrl.o ipc_ctrl.o main_ctrl.o buffer.o control.o con_cau.o loop1.o loop2.o pid.o fuzzy.o con_gf.o con_yf.o con_sf.o con_ecfm.o con_rjfm.o con_jws2.o con_msf.o con_tx.o con_mgm.o con_pfj.o con_lsf.o con_dgs.o con_cysw.o con_msjw.o con_mgyl.o
	gcc   shm_ctrl.o ipc_ctrl.o main_ctrl.o buffer.o control.o con_cau.o loop1.o loop2.o pid.o fuzzy.o con_gf.o con_yf.o con_sf.o con_ecfm.o con_rjfm.o con_jws2.o con_msf.o con_tx.o con_mgm.o con_pfj.o con_lsf.o con_dgs.o con_cysw.o con_msjw.o con_mgyl.o  -lm  -o  ctrl 
shm_ctrl.o: shm_ctrl.c proj.h
	gcc -Wall -c shm_ctrl.c
ipc_ctrl.o: ipc_ctrl.c proj.h
	gcc -Wall -c ipc_ctrl.c
main_ctrl.o: main_ctrl.c proj.h
	gcc -Wall -c main_ctrl.c
buffer.o: buffer.c proj.h
	gcc -Wall -c buffer.c
control.o:control.c proj.h
	gcc -Wall -c control.c
con_cau.o:con_cau.c proj.h
	gcc -Wall -c con_cau.c
loop1.o:loop1.c	proj.h
	gcc -Wall -c loop1.c
loop2.o:loop2.c	proj.h
	gcc -Wall -c loop2.c
pid.o:pid.c proj.h
	gcc -Wall -c pid.c
fuzzy.o:fuzzy.c proj.h
	gcc -Wall -c fuzzy.c
con_gf.o:con_gf.c proj.h
	gcc -Wall -c con_gf.c
con_yf.o:con_yf.c proj.h
	gcc -Wall -c con_yf.c
con_sf.o:con_sf.c proj.h
	gcc -Wall -c con_sf.c
con_ecfm.o:con_ecfm.c proj.h
	gcc -Wall -c con_ecfm.c
con_rjfm.o:con_rjfm.c proj.h
	gcc -Wall -c con_rjfm.c
con_jws2.o:con_jws2.c proj.h
	gcc -Wall -c con_jws2.c
con_mgyl.o:con_mgyl.c proj.h
	gcc -Wall -c con_mgyl.c
con_tx.o:con_tx.c proj.h
	gcc -Wall -c con_tx.c
con_msf.o:con_msf.c proj.h
	gcc -Wall -c con_msf.c
con_mgm.o:con_mgm.c proj.h
	gcc -Wall -c con_mgm.c
con_pfj.o:con_pfj.c proj.h
	gcc -Wall -c con_pfj.c
con_dgs.o:con_dgs.c proj.h
	gcc -Wall -c con_dgs.c
con_lsf.o:con_lsf.c proj.h
	gcc -Wall -c con_lsf.c
con_cysw.o:con_cysw.c proj.h
	gcc -Wall -c con_cysw.c
con_msjw.o:con_msjw.c proj.h
	gcc -Wall -c con_msjw.c
clean:
	rm -f ctrl
	rm -f *.o 
