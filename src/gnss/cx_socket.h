#ifndef __CX_SOCKET_H__
#define __CX_SOCKET_H__



typedef struct cx_ntrip_client_inf_{
    char *server_ip;
    int server_port;
    char *user;
    char *password;
    char *mountpoint;
    int client_running;
}cx_ntrip_client_inf;


extern int ntrip_connect_flag;

extern int cx_check_gga_ok(char* gga,int len);
extern int cx_ntrip_client_init(const char *ip, const int port,
          const char *user, const char *passwd,
          const char *mountpoint);
extern int cx_ntrip_client_init_ext(const char *ip, const int port,
          const char *user, const char *passwd,
          const char *mountpoint);

extern int cx_ntrip_client_run(void);
extern int cx_ntrip_client_stop(void);
extern int cx_rec_socket_client_data(unsigned char *data,int len);
extern int cx_send_socket_client_data(unsigned char *data,int len);


#endif
