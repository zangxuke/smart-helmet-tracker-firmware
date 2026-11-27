


#ifndef _ALIOT_COMMON_MD5_H_
#define _ALIOT_COMMON_MD5_H_


typedef struct {
    unsigned int total[2];          /*!< number of bytes processed  */
    unsigned int state[4];          /*!< intermediate digest state  */
    unsigned char buffer[64];   /*!< data block being processed */
} cx_md5_context;

/**
 * \brief          Initialize MD5 context
 *
 * \param ctx      MD5 context to be initialized
 */
void aliot_md5_init(cx_md5_context *ctx);

/**
 * \brief          Clear MD5 context
 *
 * \param ctx      MD5 context to be cleared
 */
void aliot_md5_free(cx_md5_context *ctx);

/**
 * \brief          Clone (the state of) an MD5 context
 *
 * \param dst      The destination context
 * \param src      The context to be cloned
 */
void aliot_md5_clone(cx_md5_context *dst,
                          const cx_md5_context *src);

/**
 * \brief          MD5 context setup
 *
 * \param ctx      context to be initialized
 */
void aliot_md5_starts(cx_md5_context *ctx);

/**
 * \brief          MD5 process buffer
 *
 * \param ctx      MD5 context
 * \param input    buffer holding the  data
 * \param ilen     length of the input data
 */
void aliot_md5_update(cx_md5_context *ctx, const unsigned char *input, size_t ilen);

/**
 * \brief          MD5 final digest
 *
 * \param ctx      MD5 context
 * \param output   MD5 checksum result
 */
void aliot_md5_finish(cx_md5_context *ctx, unsigned char output[16]);

/* Internal use */
void aliot_md5_process(cx_md5_context *ctx, const unsigned char data[64]);

/**
 * \brief          Output = MD5( input buffer )
 *
 * \param input    buffer holding the  data
 * \param ilen     length of the input data
 * \param output   MD5 checksum result
 */
void aliot_md5(const unsigned char *input, size_t ilen, unsigned char output[16]);


signed char aliot_hb2hex(unsigned char hb);


#endif

