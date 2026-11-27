#ifndef __CX_QL_HTTPS_NTRIP_H__
#define __CX_QL_HTTPS_NTRIP_H__


typedef struct{
    char ip[64];
    int port;
    char name[64];
    char password[64];
    char mount[64];
}https_ntrip_s;
extern https_ntrip_s cx_g_ntrip_info;

extern int cx_https_ntrip_client_certfication_init(void);
extern int http_ntrip_post_test(void);
extern bool http_ntrip_post_upload_gga(char *gga);
extern int cx_ntrip_json_parse(char *Payload,int len);
extern int cx_ntrip_info_json_parse(char *Payload,int len);
extern int http_ntrip_get_info(void);

#endif
