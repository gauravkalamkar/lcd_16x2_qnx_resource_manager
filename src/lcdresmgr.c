// lcd_i2c_resmgr.c
#include <errno.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdbool.h>
#include <signal.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <devctl.h>
#include <hw/i2c.h>
#include <fcntl.h>

/* ======================================================================
 * LCD command enum (HD44780 compatible)
 * ====================================================================== */
typedef enum
{
    LCD_CMD_CLEAR_DISPLAY              = 0x01,
    LCD_CMD_RETURN_HOME                = 0x02,

    LCD_CMD_ENTRY_DEC_NO_SHIFT         = 0x04,
    LCD_CMD_ENTRY_DEC_SHIFT            = 0x05,
    LCD_CMD_ENTRY_INC_NO_SHIFT         = 0x06,
    LCD_CMD_ENTRY_INC_SHIFT            = 0x07,

    LCD_CMD_DISPLAY_OFF_CURSOR_OFF     = 0x08,
    LCD_CMD_DISPLAY_ON_CURSOR_OFF      = 0x0C,
    LCD_CMD_DISPLAY_ON_CURSOR_ON       = 0x0E,
    LCD_CMD_DISPLAY_ON_CURSOR_BLINK    = 0x0F,

    LCD_CMD_CURSOR_SHIFT_LEFT          = 0x10,
    LCD_CMD_CURSOR_SHIFT_RIGHT         = 0x14,
    LCD_CMD_DISPLAY_SHIFT_LEFT         = 0x18,
    LCD_CMD_DISPLAY_SHIFT_RIGHT        = 0x1C,

    LCD_CMD_FUNCSET_8BIT_1LINE_5x8     = 0x30,
    LCD_CMD_FUNCSET_8BIT_1LINE_5x10    = 0x34,
    LCD_CMD_FUNCSET_8BIT_2LINE_5x8     = 0x38,

    LCD_CMD_FUNCSET_4BIT_1LINE_5x8     = 0x20,
    LCD_CMD_FUNCSET_4BIT_1LINE_5x10    = 0x24,
    LCD_CMD_FUNCSET_4BIT_2LINE_5x8     = 0x28,

    LCD_CMD_SET_CGRAM_ADDR_BASE        = 0x40,
    LCD_CMD_SET_DDRAM_ADDR_BASE        = 0x80,

    LCD_CMD_CURSOR_LINE1_HOME          = 0x80,
    LCD_CMD_CURSOR_LINE2_HOME          = 0xC0

} lcd_cmd_t;


/* ======================================================================
 * Globals
 * ====================================================================== */
static resmgr_connect_funcs_t connect_funcs;
static resmgr_io_funcs_t      io_funcs;
static iofunc_attr_t          attr;

const char* I2C_DEVICE = "/dev/i2c1";
const char* LCD_DEVICE = "/dev/lcd";
uint8_t BACKLIGHT = 0x08;
uint8_t ENABLE    = 0x04;
uint8_t RW        = 0x02;
uint8_t RS        = 0x01;

int fd = -1;
_Uint32t addr = 0x27;
bool backlit = true;

resmgr_attr_t resmgr_attr_global;
dispatch_t *dpp_global = NULL;
int attach_id = -1;


/* ======================================================================
 * Low-level I2C
 * ====================================================================== */
int writei2c(uint8_t val)
{
    iov_t siov[2];
    i2c_send_t hdr;

    memset(&hdr, 0, sizeof(hdr));
    hdr.slave.addr = addr;
    hdr.slave.fmt  = I2C_ADDRFMT_7BIT;
    hdr.len = 1;

    SETIOV(&siov[0], &hdr, sizeof(hdr));
    SETIOV(&siov[1], &val, 1);

    int rc = devctlv(fd, DCMD_I2C_SEND, 2, 0, siov, NULL, NULL);
    if (rc != EOK) {
        errno = rc;
        perror("devctlv(DCMD_I2C_SEND)");
        return -1;
    }
    return 0;
}


/* ======================================================================
 * LCD command write
 * ====================================================================== */
void lcdcmd(uint8_t value)
{
    uint8_t high = value & 0xF0;
    uint8_t low  = (value << 4) & 0xF0;
    uint8_t bl = (backlit ? BACKLIGHT : 0);

    writei2c(high | ENABLE | bl);
    usleep(80);
    writei2c((high & ~ENABLE) | bl);
    usleep(80);

    writei2c(low | ENABLE | bl);
    usleep(80);
    writei2c((low & ~ENABLE) | bl);
    usleep(80);
}


/* ======================================================================
 * Data write
 * ====================================================================== */
int writebyte(uint8_t value)
{
    uint8_t high = value & 0xF0;
    uint8_t low  = (value << 4) & 0xF0;
    uint8_t bl = (backlit ? BACKLIGHT : 0);

    writei2c(high | ENABLE | RS | bl);
    usleep(80);
    writei2c((high & ~ENABLE) | RS | bl);
    usleep(80);

    writei2c(low | ENABLE | RS | bl);
    usleep(80);
    writei2c((low & ~ENABLE) | RS | bl);
    usleep(80);

    return 0;
}


/* ======================================================================
 * Helpers
 * ====================================================================== */
void cleardisplay()
{
    lcdcmd(LCD_CMD_CLEAR_DISPLAY);
    usleep(2000);
}

void turnonbacklit()
{
    backlit = true;
    writei2c(BACKLIGHT);
}


/* ======================================================================
 * Init
 * ====================================================================== */
void initlcd()
{
    usleep(50000);

    writei2c(0x30 | BACKLIGHT);
    usleep(4500);
    writei2c(0x30 | BACKLIGHT);
    usleep(4500);
    writei2c(0x30 | BACKLIGHT);
    usleep(150);

    writei2c(0x20 | BACKLIGHT);
    usleep(150);

    lcdcmd(LCD_CMD_FUNCSET_4BIT_2LINE_5x8);
    lcdcmd(LCD_CMD_DISPLAY_ON_CURSOR_OFF);
    lcdcmd(LCD_CMD_ENTRY_INC_NO_SHIFT);
    cleardisplay();
}


/* ======================================================================
 * write() handler — supports newline → 2nd line
 * ====================================================================== */
int io_write (resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status;
    char *buf = NULL;
    size_t nbytes;

    if ((status = iofunc_write_verify(ctp, msg, ocb, NULL)) != EOK)
        return status;

    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    nbytes = _IO_WRITE_GET_NBYTES(msg);

    if (nbytes > (size_t)ctp->info.srcmsglen - (size_t)ctp->offset - sizeof(io_write_t))
        return EBADMSG;

    _IO_SET_WRITE_NBYTES(ctp, nbytes);

    buf = malloc(nbytes + 1);
    if (!buf) return ENOMEM;

    if (resmgr_msgread(ctp, buf, nbytes, sizeof(msg->i)) != nbytes) {
        free(buf);
        return EIO;
    }

    buf[nbytes] = '\0';

    for (size_t i = 0; i < nbytes; ++i)
    {
        if (buf[i] == '\n') {
            lcdcmd(LCD_CMD_CURSOR_LINE2_HOME);
            continue;
        }
        writebyte((uint8_t)buf[i]);
    }

    free(buf);

    if (nbytes > 0)
        ocb->attr->flags |= IOFUNC_ATTR_MTIME | IOFUNC_ATTR_CTIME;

    return _RESMGR_NPARTS(0);
}


/* ======================================================================
 * cleanup
 * ====================================================================== */
void cleanup_and_exit(int signo)
{
    if (dpp_global && attach_id != -1)
        resmgr_detach(dpp_global, attach_id, NULL);

    if (dpp_global)
        dispatch_destroy(dpp_global);

    if (fd >= 0)
        close(fd);

    _Exit(EXIT_SUCCESS);
}


/* ======================================================================
 * main()
 * ====================================================================== */
int main(int argc, char **argv)
{
    dispatch_context_t *ctp;

    signal(SIGINT, cleanup_and_exit);
    signal(SIGTERM, cleanup_and_exit);

    fd = open(I2C_DEVICE, O_RDWR);
    if (fd < 0) {
        perror("open /dev/i2c1");
        return 1;
    }

    turnonbacklit();
    initlcd();

    dpp_global = dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK);
    if (!dpp_global) return EXIT_FAILURE;

    memset(&resmgr_attr_global, 0, sizeof resmgr_attr_global);
    resmgr_attr_global.nparts_max = 1;
    resmgr_attr_global.msg_max_size = 2048;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
                     _RESMGR_IO_NFUNCS, &io_funcs);

    io_funcs.write = io_write;

    iofunc_attr_init(&attr, S_IFNAM | 0666, 0, 0);

    attach_id = resmgr_attach(
        dpp_global,
        &resmgr_attr_global,
		LCD_DEVICE,
        _FTYPE_ANY,
        0,
        &connect_funcs,
        &io_funcs,
        &attr);

    ctp = dispatch_context_alloc(dpp_global);

    for (;;) {
        if (!(ctp = dispatch_block(ctp)))
            break;
        dispatch_handler(ctp);
    }

    cleanup_and_exit(0);
    return EXIT_SUCCESS;
}
