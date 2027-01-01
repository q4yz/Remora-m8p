/* io-board.c with its main() renamed (run.sh), and a way to end it */
#include "../io-board.c"

void io_board_quit(void);
void io_board_quit(void)
{
    g_stop = 1;
}
