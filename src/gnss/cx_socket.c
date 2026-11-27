
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_sockets.h"
#include "qosa_ip_addr.h"
#include "qosa_datacall.h"
#include "cx_datacall.h"

#include "cx_socket.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "ntrip_util.h"

#define TCP_CONNECT_TIMEOUT_S       10
#define TCP_RECV_TIMEOUT_S          3
#define TCP_CLOSE_LINGER_TIME_S     10
#define PROFILE_IDX                 1


static cx_ntrip_client_inf ntrip_client_inf;
static int sock_fd = -1;

int ntrip_connect_flag = 0;



int cx_check_gga_ok(char* gga,int len)
{
    int i;

    for(i = 0; i < len; i++)
    {
        if(gga[i] == '*')
        {
            gga[i+3] = '\r';
            gga[i+4] = '\n';
            gga[i+5] = '\0';
            return (i+ 5);
        }
    }
    return 0;
}

static int sockets_tcp_client(void);

int cx_ntrip_client_init(const char *ip, const int port,
          const char *user, const char *passwd,
          const char *mountpoint) 
{
    ntrip_client_inf.server_ip = systemset.ntrip_ip;
    ntrip_client_inf.server_port = systemset.ntrip_port;
    ntrip_client_inf.user = systemset.ntrip_name;
    ntrip_client_inf.password = systemset.ntrip_pwd;
    ntrip_client_inf.mountpoint = systemset.ntrip_mount;
    ntrip_client_inf.client_running = 0;
    if(strcmp(ntrip_client_inf.server_ip,"NULL") == 0)
        return -1;
    if(strcmp(ntrip_client_inf.user,"NULL") == 0)
        return -1;
    if(strcmp(ntrip_client_inf.password,"NULL") == 0)
        return -1;
    if(strcmp(ntrip_client_inf.mountpoint,"NULL") == 0)
        return -1;
    if(ntrip_client_inf.server_port == 0)
        return -1;
    return 0;
}
          
int cx_ntrip_client_init_ext(const char *ip, const int port,
        const char *user, const char *passwd,
        const char *mountpoint) 
{
  ntrip_client_inf.server_ip = (char *)ip;
  ntrip_client_inf.server_port = (int)port;
  ntrip_client_inf.user = (char *)user;
  ntrip_client_inf.password = (char *)passwd;
  ntrip_client_inf.mountpoint = (char *)mountpoint;
  ntrip_client_inf.client_running = 0;
  if(strcmp(ntrip_client_inf.server_ip,"NULL") == 0)
      return -1;
  if(strcmp(ntrip_client_inf.user,"NULL") == 0)
      return -1;
  if(strcmp(ntrip_client_inf.password,"NULL") == 0)
      return -1;
  if(strcmp(ntrip_client_inf.mountpoint,"NULL") == 0)
      return -1;
  if(ntrip_client_inf.server_port == 0)
      return -1;
  return 0;
}

int cx_ntrip_client_run(void) {

    int ret = -1;
    char recv_buf[1024] = {0};
    char request_data[1024] = {0};
    char userinfo_raw[48] = {0};
    char userinfo[64] = {0};
    char agent[] = "NTRIP GNSSInternetRadio/1.4.10";
    // Generate base64 encoding of username and password.
    snprintf(userinfo_raw, sizeof(userinfo_raw) , "%s:%s",
        ntrip_client_inf.user, ntrip_client_inf.password);
    Base64Encode((const char *)userinfo_raw, userinfo);
    mprintf("Base64Encode,raw:\n%s\nencode:\n%s\n",userinfo_raw, userinfo);
    // Generate request data format of ntrip.
    snprintf(request_data, sizeof(request_data),
        "GET /%s HTTP/1.0\r\n" 
        "User-Agent: %s\r\n"
        "Authorization: Basic %s\r\n"
        "Accept: */*\r\n"
        "Connection: close\r\n"
        "\r\n",
        ntrip_client_inf.mountpoint, agent, userinfo);


      /*check ip or www*/
    ret = sockets_tcp_client();
    if(ret<0)
    {
        mprintf("sockets_tcp_client error\r\n%s\r\n",ret);
        goto exit;
    }
    mprintf("request_data:\r\n%s\r\n",request_data);
    //mprintf("userinfo:\r\n%s\r\n",userinfo);
  // Send request data.
    ret = cx_send_socket_client_data((unsigned char*)request_data,strlen(request_data));
    if(ret<0)
    {
        mprintf("cx_send_socket_client_data error\r\n%s\r\n",ret);
        goto exit;
    }

    mprintf("Send request sucess!!! waitting for request to connect\n");   
    // Waitting for request to connect caster success.
    int timeout = 10;
    while (timeout-->0) 
    {
        mprintf("timeout:%d\r\n",timeout);
        memset(recv_buf,0,1024);
        ret = cx_rec_socket_client_data((unsigned char*)recv_buf,1024);
        mprintf("recv_buf:%s\r\n",recv_buf);
        if (ret > 0) 
        {

            if ((strstr(recv_buf,"HTTP/1.0 200 OK") != NULL) ||
            (strstr(recv_buf,"ICY 200 OK") != NULL)) 
            {
                int str_len;
                char *cx_gga_data_ntrip = g_gga_buffer;//[256]="$GNGGA,071359.00,4003.13096378,N,11619.88871911,E,2,23,1.29,11.7864,M,,M,5,0000*6A\r\n";
                int cx_gga_data_ntrip_len = strlen(cx_gga_data_ntrip);
                cx_check_gga_ok(cx_gga_data_ntrip,cx_gga_data_ntrip_len);
                str_len = strlen(cx_gga_data_ntrip);
                mprintf("cx_send_socket_client_data gga:%s,len:%d,strlen:%d\n",cx_gga_data_ntrip,cx_gga_data_ntrip_len,str_len);
                ret = cx_send_socket_client_data((unsigned char*)cx_gga_data_ntrip, str_len);
                if (ret < 0) 
                {
                    mprintf("Send gpgga data fail\n");
                    goto exit;
                }
                ntrip_connect_flag = 1;
                break;
            }
        }else
        {
            qosa_task_sleep_ms(1000);
        }
    }

    if (timeout <= 0) 
    {
        mprintf("NtripCaster[%s:%d %s %s %s] access failed!!!\n",
            ntrip_client_inf.server_ip, ntrip_client_inf.server_port,
            ntrip_client_inf.user, ntrip_client_inf.password, ntrip_client_inf.mountpoint);
        goto exit;
    }
    return 0;
    exit:
    ntrip_connect_flag = 0;
    return -1;
}

int cx_ntrip_client_stop(void)
{

    
    if(sock_fd != 0)
    {
        close(sock_fd);
        sock_fd = 0;
    }
    ntrip_connect_flag = 0;
    return 0;
}

static int cx_do_tcp_client_connect(void)
{
    int                sock_nbio    = 1;
    int                ret            = 0;
    int                sock_error  = 0;
    socklen_t        optlen = 0;
    fd_set             read_fds, write_fds;
    struct timeval    t;
    struct addrinfo       /* * res,*/ hints;
    struct sockaddr_in    ip4_svr_addr;
    struct sockaddr_in    ip4_local_addr = {0};
    int i;
    struct addrinfo *pres = NULL;	
    int profile_idx = CX_PROFILE_IDX;
    uint8_t nSim = CX_SIM_IDX;
    qosa_datacall_ip_info_t info;
    struct sockaddr_in * sin_res;
    


    memset(&hints, 0, sizeof(struct addrinfo));
    
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    if(getaddrinfo(ntrip_client_inf.server_ip, NULL, &hints, &pres) != 0)
    {
        mprintf("*** DNS fail ***\r\n");
        goto exit;
    }

    ret = socket(AF_INET, SOCK_STREAM, 0);
    if(ret < 0)
    {
        mprintf("*** socket create fail ***\r\n");
        goto exit;
    }

    sock_fd = ret;

    ioctl(sock_fd, FIONBIO, &sock_nbio);
    
    ret = qosa_datacall_get_ip_info(qosa_datacall_conn_new(nSim, profile_idx, QOSA_DATACALL_CONN_TCPIP), &info);
    memset(&ip4_local_addr,0,sizeof(struct sockaddr_in));
    ip4_local_addr.sin_family = AF_INET;
    ip4_local_addr.sin_port = 0;
    if (info.ip_type == QOSA_PDP_IPV4 || info.ip_type == QOSA_PDP_IPV4V6) {
        char ip4addr_buf[16] = {0};
        qosa_ip_addr_inet_ntop(QOSA_IP_ADDR_AF_INET, &info.ipv4_ip.addr.ipv4_addr, ip4addr_buf, sizeof(ip4addr_buf));
        inet_aton(ip4addr_buf, &ip4_local_addr.sin_addr);
    }
    
    ret = bind(sock_fd, (struct sockaddr *)&ip4_local_addr, sizeof(ip4_local_addr));
    if(ret < 0)
    {
        mprintf("*** bind fail ***\r\n");
        goto exit;
    }
    mprintf("*** res->ai_flags:%d ***\r\n",pres->ai_flags);
    mprintf("*** res->ai_family:%d ***\r\n",pres->ai_family);
    mprintf("*** res->ai_protocol:%d ***\r\n",pres->ai_protocol);
    mprintf("*** res->ai_socktype:%d ***\r\n",pres->ai_socktype);
    mprintf("*** res->ai_addrlen:%d ***\r\n",pres->ai_addrlen);
    mprintf("*** res->ai_addr:%d ***\r\n",pres->ai_addr->sa_len);
    mprintf("*** res->ai_addr:%d ***\r\n",pres->ai_addr->sa_family);
    for(i = 0; i < 14; i++)
    {
        mprintf("%d,",pres->ai_addr->sa_data[i]);
    }
    mprintf("\r\n");
    mprintf("*** res->ai_canonname:%s ***\r\n",pres->ai_canonname);
    memset(&ip4_svr_addr,0,sizeof(struct sockaddr_in));
    sin_res = (struct sockaddr_in *)pres->ai_addr;
        
    ip4_svr_addr.sin_family = AF_INET; 
    ip4_svr_addr.sin_port = htons(ntrip_client_inf.server_port);
    ip4_svr_addr.sin_addr = sin_res->sin_addr;

    ret = connect(sock_fd, (struct sockaddr *)&ip4_svr_addr, sizeof(ip4_svr_addr));

    mprintf("connect ret: %d, errno: %u\r\n", ret, errno);

    if(ret == -1 && errno != EINPROGRESS)
    {
        mprintf("*** connect fail ***\r\n");
        goto exit;
    }

    t.tv_sec = TCP_CONNECT_TIMEOUT_S;
    t.tv_usec = 0;

    FD_ZERO(&read_fds);
    FD_ZERO(&write_fds);

    FD_SET(sock_fd, &read_fds);
    FD_SET(sock_fd, &write_fds);

    ret = select(sock_fd + 1, &read_fds, &write_fds, NULL, &t);

    mprintf("select ret: %d\r\n", ret);

    if(ret <= 0)
    {
        mprintf("*** select timeout or error ***\r\n");
        goto exit;
    }

    if(!FD_ISSET(sock_fd, &read_fds) && !FD_ISSET(sock_fd, &write_fds))
    {
        mprintf("*** connect fail ***\r\n");
        goto exit;
    }
    else if(FD_ISSET(sock_fd, &read_fds) && FD_ISSET(sock_fd, &write_fds))
    {
        optlen = sizeof(sock_error);
        ret = getsockopt(sock_fd, SOL_SOCKET, SO_ERROR, &sock_error, &optlen);
        if(ret == 0 && sock_error == 0)
        {
            mprintf("connect success\r\n");
        }
        else
        {
            mprintf("*** connect fail, sock_err = %d, errno = %u ***\r\n", sock_error, errno);
            goto exit;
        }
    }
    else if(!FD_ISSET(sock_fd, &read_fds) && FD_ISSET(sock_fd, &write_fds))
    {
        mprintf("connect success\r\n");
    }
    else if(FD_ISSET(sock_fd, &read_fds) && !FD_ISSET(sock_fd, &write_fds))
    {
        mprintf("*** connect fail ***\r\n");
        goto exit;
    }
    else
    {
        mprintf("*** connect fail ***\r\n");
        goto exit;
    }
    if(pres!=NULL)
    {
        freeaddrinfo(pres);
        pres = NULL;
    }
    return 0;
exit:
    cx_ntrip_client_stop();
    return -1;
}

int cx_send_socket_client_data(unsigned char *data,int len)
{
    int ret;
    if(sock_fd > 0)
        ret = send(sock_fd, (const void*)data, len, 0);
    else
        ret = -1;
    //mprintf("cx_send_socket_client_data(%d):%s", ret, data);
    if(ret < 0)
    {
        mprintf("*** cx_send_socket_client_data send fail ***\r\n");
        ntrip_connect_flag = 0;
        return -1;
    }
    return 0;
}
int cx_rec_socket_client_data(unsigned char *data,int len)
{    
    int                ret            = 0;
    fd_set             read_fds;
    struct timeval    t;



    t.tv_sec = TCP_RECV_TIMEOUT_S;
    t.tv_usec = 0;

    FD_ZERO(&read_fds);
    FD_SET(sock_fd, &read_fds);

    if(sock_fd < 0)
        goto exit;
    
    ret = select(sock_fd + 1, &read_fds, NULL, NULL, &t);

    mprintf("select ret: %d\r\n", ret);

    if(ret < 0) // 0 timeout, -1 error
    {
        mprintf("*** select timeout or error(%d) ***\r\n",ret);
        goto exit;
    }

    if(FD_ISSET(sock_fd, &read_fds))
    {
        ret = recv(sock_fd, data, len, 0);
        if(ret > 0)
        {
            mprintf("recv data: [%d]:%02x,%02x,%02x,%02x\r\n", ret,data[0],data[1],data[2],data[3]);
        }
        else if(ret == 0)
        {
            mprintf("*** peer closed ***,%d\r\n",ret);
            return 0;
        }
        else
        {
            if(!(errno == EINTR || errno == EWOULDBLOCK || errno == EAGAIN))
            {
                mprintf("*** error occurs ***%d,%d\r\n",ret,errno);
                goto exit;
            }
            else
            {
                mprintf("wait for a while\r\n");
                qosa_task_sleep_ms(20);
            }
        }
    }
    else
    {
        mprintf("FD_ISSET :select ret: %d\r\n", ret);
        return -1;
    }
    return ret;
exit:
    ntrip_connect_flag = 0;
    return -1;
}

static int sockets_tcp_client(void)
{
    char ip4_addr_str[16] = {0};
    int ret;

    ret = cx_datacall_register(ip4_addr_str);

    mprintf("========== sockets_tcp_client:%s ...\r\n",ip4_addr_str);

    if(ret == 0)
    {
        return cx_do_tcp_client_connect();
    }
    mprintf("========== sockets tcp test finished\r\n");
    ntrip_connect_flag = 0;
    return -1;
}

