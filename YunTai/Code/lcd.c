#include "lcd.h"
#include "lcdfont.h"

/**
************************************************************************
* @brief:      	LCD_Writ_Bus: LCD´®ĞĞÊı¾İĞ´Èëº¯Êı
* @param:      	dat - ÒªĞ´ÈëµÄ´®ĞĞÊı¾İ
* @retval:     	void
* @details:    	½«´®ĞĞÊı¾İĞ´ÈëLCD£¬¸ù¾İÊ¹ÓÃµÄÍ¨ĞÅ·½Ê½Ñ¡ÔñÊ¹ÓÃÈí¼şÄ£ÄâSPI£¨USE_ANALOG_SPIºê¶¨ÒåÎªÕæ£©»òÓ²¼şSPI¡£
*               - µ±USE_ANALOG_SPIºê¶¨ÒåÎªÕæÊ±£¬Í¨¹ıGPIO¿ØÖÆSCLK¡¢MOSIºÍCSĞÅºÅ£¬Ñ­»·½«8Î»Êı¾İĞ´Èë¡£
*               - µ±USE_ANALOG_SPIºê¶¨ÒåÎª¼ÙÊ±£¬Í¨¹ıHAL_SPI_Transmitº¯ÊıÊ¹ÓÃÓ²¼şSPI´«Êä1×Ö½ÚÊı¾İ¡£
************************************************************************
**/
void LCD_Writ_Bus(uint8_t dat) 
{	
	LCD_CS_Clr();
#if USE_ANALOG_SPI
	for(uint8_t i=0;i<8;i++) {			  
		LCD_SCLK_Clr();
		if(dat&0x80) {
		   LCD_MOSI_Set();
		} else {
		   LCD_MOSI_Clr();
		}
		LCD_SCLK_Set();
		dat<<=1;
	}
#else
	HAL_SPI_Transmit(&hspi1, &dat, 1, 0xffff);
#endif	
  LCD_CS_Set();	
}
/**
************************************************************************
* @brief:      	LCD_WR_DATA8: ÏòLCDĞ´Èë8Î»Êı¾İ
* @param:      	dat - ÒªĞ´ÈëµÄ8Î»Êı¾İ
* @retval:     	void
* @details:    	µ÷ÓÃLCD_Writ_Busº¯Êı½«8Î»Êı¾İĞ´ÈëLCD¡£
************************************************************************
**/
void LCD_WR_DATA8(uint8_t dat)
{
	LCD_Writ_Bus(dat);
}
/**
************************************************************************
* @brief:      	LCD_WR_DATA: ÏòLCDĞ´Èë16Î»Êı¾İ
* @param:      	dat - ÒªĞ´ÈëµÄ16Î»Êı¾İ
* @retval:     	void
* @details:    	µ÷ÓÃLCD_Writ_Busº¯Êı½«16Î»Êı¾İµÄ¸ß8Î»ºÍµÍ8Î»·Ö±ğĞ´ÈëLCD¡£
************************************************************************
**/
void LCD_WR_DATA(uint16_t dat)
{
	LCD_Writ_Bus(dat>>8);
	LCD_Writ_Bus(dat);
}
/**
************************************************************************
* @brief:      	LCD_WR_REG: ÏòLCDĞ´Èë¼Ä´æÆ÷µØÖ·
* @param:      	dat - ÒªĞ´ÈëµÄ¼Ä´æÆ÷µØÖ·
* @retval:     	void
* @details:    	Í¨¹ıµ÷ÓÃLCD_Writ_Busº¯ÊıÏòLCDĞ´Èë¼Ä´æÆ÷µØÖ·¡£
************************************************************************
**/
void LCD_WR_REG(uint8_t dat)
{
	LCD_DC_Clr();//Ğ´ÃüÁî
	LCD_Writ_Bus(dat);
	LCD_DC_Set();//Ğ´Êı¾İ
}
/**
************************************************************************
* @brief:      	LCD_Address_Set: ÉèÖÃLCDÏÔÊ¾ÇøÓòµÄµØÖ··¶Î§
* @param:      	x1, y1, x2, y2 - ÏÔÊ¾ÇøÓòµÄ×óÉÏ½ÇºÍÓÒÏÂ½Ç×ø±ê
* @retval:     	void
* @details:    	¸ù¾İÆÁÄ»·½ÏòÍ¨¹ıµ÷ÓÃLCD_WR_REGºÍLCD_WR_DATAº¯Êı£¬ÉèÖÃLCDµÄÁĞµØÖ·ºÍĞĞµØÖ·£¬È»ºóĞ´Èë´¢´æÆ÷½øĞĞÏÔÊ¾¡£
************************************************************************
**/
void LCD_Address_Set(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2)
{
	if(USE_HORIZONTAL==0)
	{
		LCD_WR_REG(0x2a);//ÁĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(x1);
		LCD_WR_DATA(x2);
		LCD_WR_REG(0x2b);//ĞĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(y1+20);
		LCD_WR_DATA(y2+20);
		LCD_WR_REG(0x2c);//´¢´æÆ÷Ğ´
	}
	else if(USE_HORIZONTAL==1)
	{
		LCD_WR_REG(0x2a);//ÁĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(x1);
		LCD_WR_DATA(x2);
		LCD_WR_REG(0x2b);//ĞĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(y1+20);
		LCD_WR_DATA(y2+20);
		LCD_WR_REG(0x2c);//´¢´æÆ÷Ğ´
	}
	else if(USE_HORIZONTAL==2)
	{
		LCD_WR_REG(0x2a);//ÁĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(x1+20);
		LCD_WR_DATA(x2+20);
		LCD_WR_REG(0x2b);//ĞĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(y1);
		LCD_WR_DATA(y2);
		LCD_WR_REG(0x2c);//´¢´æÆ÷Ğ´
	}
	else
	{
		LCD_WR_REG(0x2a);//ÁĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(x1+20);
		LCD_WR_DATA(x2+20);
		LCD_WR_REG(0x2b);//ĞĞµØÖ·ÉèÖÃ
		LCD_WR_DATA(y1);
		LCD_WR_DATA(y2);
		LCD_WR_REG(0x2c);//´¢´æÆ÷Ğ´
	}
}
/**
************************************************************************
* @brief:      	LCD_Fill: ÔÚLCDÖ¸¶¨ÇøÓòÌî³äÖ¸¶¨ÑÕÉ«
* @param:      	xsta, ysta, xend, yend - Ìî³äÇøÓòµÄ×óÉÏ½ÇºÍÓÒÏÂ½Ç×ø±ê
*              	color - Ìî³äÑÕÉ«
* @retval:     	void
* @details:    	Í¨¹ıµ÷ÓÃLCD_Address_Setº¯ÊıÉèÖÃLCDÏÔÊ¾ÇøÓòµÄµØÖ··¶Î§£¬È»ºóÔÚ¸Ã·¶Î§ÄÚÌî³äÖ¸¶¨ÑÕÉ«¡£
************************************************************************
**/
void LCD_Fill(uint16_t xsta,uint16_t ysta,uint16_t xend,uint16_t yend,uint16_t color)
{          
	uint16_t i,j; 
	LCD_Address_Set(xsta,ysta,xend-1,yend-1);//ÉèÖÃÏÔÊ¾·¶Î§
	for(i=ysta;i<yend;i++)
	{													   	 	
		for(j=xsta;j<xend;j++)
		{
			LCD_WR_DATA(color);
		}
	} 					  	    
}
/**
************************************************************************
* @brief:      	LCD_DrawPoint: ÔÚLCDÖ¸¶¨Î»ÖÃ»­µã
* @param:      	x, y - µãµÄ×ø±ê
*              	color - µãµÄÑÕÉ«
* @retval:     	void
* @details:    	Í¨¹ıµ÷ÓÃLCD_Address_Setº¯ÊıÉèÖÃLCDÏÔÊ¾ÇøÓòµÄµØÖ··¶Î§£¬È»ºóÔÚÖ¸¶¨Î»ÖÃ»­µã£¬ÑÕÉ«ÓÉcolor²ÎÊıÖ¸¶¨¡£
************************************************************************
**/
void LCD_DrawPoint(uint16_t x,uint16_t y,uint16_t color)
{
	LCD_Address_Set(x,y,x,y);//ÉèÖÃ¹â±êÎ»ÖÃ 
	LCD_WR_DATA(color);
} 
/**
************************************************************************
* @brief:      	LCD_DrawLine: ÔÚLCDÉÏ»­Ïß
* @param:      	x1, y1 - ÏßµÄÆğÊ¼×ø±ê
*              	x2, y2 - ÏßµÄ½áÊø×ø±ê
*              	color - ÏßµÄÑÕÉ«
* @retval:     	void
* @details:    	Í¨¹ı¼ÆËã×ø±êÔöÁ¿£¬Ñ¡Ôñ»ù±¾ÔöÁ¿×ø±êÖá£¬´ÓÆğÊ¼×ø±êµ½½áÊø×ø±êÖğµã»­Ïß£¬ÑÕÉ«ÓÉcolor²ÎÊıÖ¸¶¨¡£
************************************************************************
**/
void LCD_DrawLine(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2,uint16_t color)
{
	uint16_t t; 
	int xerr=0,yerr=0,delta_x,delta_y,distance;
	int incx,incy,uRow,uCol;
	delta_x=x2-x1; //¼ÆËã×ø±êÔöÁ¿ 
	delta_y=y2-y1;
	uRow=x1;//»­ÏßÆğµã×ø±ê
	uCol=y1;
	if(delta_x>0)incx=1; //ÉèÖÃµ¥²½·½Ïò 
	else if (delta_x==0)incx=0;//´¹Ö±Ïß 
	else {incx=-1;delta_x=-delta_x;}
	if(delta_y>0)incy=1;
	else if (delta_y==0)incy=0;//Ë®Æ½Ïß 
	else {incy=-1;delta_y=-delta_y;}
	if(delta_x>delta_y)distance=delta_x; //Ñ¡È¡»ù±¾ÔöÁ¿×ø±êÖá 
	else distance=delta_y;
	for(t=0;t<distance+1;t++)
	{
		LCD_DrawPoint(uRow,uCol,color);//»­µã
		xerr+=delta_x;
		yerr+=delta_y;
		if(xerr>distance)
		{
			xerr-=distance;
			uRow+=incx;
		}
		if(yerr>distance)
		{
			yerr-=distance;
			uCol+=incy;
		}
	}
}
/**
************************************************************************
* @brief:      	LCD_DrawRectangle: ÔÚLCDÉÏ»­¾ØĞÎ
* @param:      	x1, y1 - ¾ØĞÎµÄ×óÉÏ½Ç×ø±ê
*              	x2, y2 - ¾ØĞÎµÄÓÒÏÂ½Ç×ø±ê
*              	color - ¾ØĞÎµÄÑÕÉ«
* @retval:     	void
* @details:    	Í¨¹ıµ÷ÓÃLCD_DrawLineº¯Êı»­³ö¾ØĞÎµÄËÄÌõ±ß£¬ÑÕÉ«ÓÉcolor²ÎÊıÖ¸¶¨¡£
************************************************************************
**/
void LCD_DrawRectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,uint16_t color)
{
	LCD_DrawLine(x1,y1,x2,y1,color);
	LCD_DrawLine(x1,y1,x1,y2,color);
	LCD_DrawLine(x1,y2,x2,y2,color);
	LCD_DrawLine(x2,y1,x2,y2,color);
}
/**
************************************************************************
* @brief:      	Draw_Circle: ÔÚLCDÉÏ»­Ô²
* @param:      	x0, y0 - Ô²ĞÄ×ø±ê
*              	r - Ô²µÄ°ë¾¶
*              	color - Ô²µÄÑÕÉ«
* @retval:     	void
* @details:    	Ê¹ÓÃÖĞµã»­Ô²·¨£¬ÒÔÔ²ĞÄ(x0, y0)ÎªÖĞĞÄ£¬°ë¾¶Îªr£¬ÔÚLCDÉÏ»­³öÔ²£¬
*              	ÑÕÉ«ÓÉcolor²ÎÊıÖ¸¶¨¡£
************************************************************************
**/
void Draw_Circle(uint16_t x0,uint16_t y0,uint8_t r,uint16_t color)
{
	int a,b;
	a=0;b=r;	  
	while(a<=b)
	{
		LCD_DrawPoint(x0-b,y0-a,color);             //3           
		LCD_DrawPoint(x0+b,y0-a,color);             //0           
		LCD_DrawPoint(x0-a,y0+b,color);             //1                
		LCD_DrawPoint(x0-a,y0-b,color);             //2             
		LCD_DrawPoint(x0+b,y0+a,color);             //4               
		LCD_DrawPoint(x0+a,y0-b,color);             //5
		LCD_DrawPoint(x0+a,y0+b,color);             //6 
		LCD_DrawPoint(x0-b,y0+a,color);             //7
		a++;
		if((a*a+b*b)>(r*r))//ÅĞ¶ÏÒª»­µÄµãÊÇ·ñ¹ıÔ¶
		{
			b--;
		}
	}
}
/**
************************************************************************
* @brief:      	LCD_ShowChinese: ÔÚLCDÉÏÏÔÊ¾ºº×Ö×Ö·û´®
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾ºº×Ö×Ö·û´®µÄ×óÉÏ½Ç×ø±ê
*              	s - ÒªÏÔÊ¾µÄºº×Ö×Ö·û´®£¬Ã¿¸öºº×ÖÕ¼Á½¸ö×Ö½Ú
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ºº×Ö×ÖÌå´óĞ¡£¬Ö§³Ö12x12¡¢16x16¡¢24x24¡¢32x32
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	¸ù¾İsizeyÑ¡Ôñ×ÖÌå´óĞ¡£¬ÔÚLCDÉÏÏÔÊ¾ºº×Ö×Ö·û´®£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½¡£
************************************************************************
**/
void LCD_ShowChinese(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	while(*s!=0)
	{
		if(sizey==12) LCD_ShowChinese12x12(x,y,s,fc,bc,sizey,mode);
		else if(sizey==16) LCD_ShowChinese16x16(x,y,s,fc,bc,sizey,mode);
		else if(sizey==24) LCD_ShowChinese24x24(x,y,s,fc,bc,sizey,mode);
		else if(sizey==32) LCD_ShowChinese32x32(x,y,s,fc,bc,sizey,mode);
		else return;
		s+=2;
		x+=sizey;
	}
}
/**
************************************************************************
* @brief:      	LCD_ShowChinese12x12: ÔÚLCDÉÏÏÔÊ¾12x12ºº×Ö
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾ºº×ÖµÄ×óÉÏ½Ç×ø±ê
*              	s - ÒªÏÔÊ¾µÄºº×Ö£¬Ã¿¸öºº×ÖÕ¼Á½¸ö×Ö½Ú
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ºº×Ö×ÖÌå´óĞ¡£¬Ö§³Ö12x12
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾12x12ºº×Ö£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½¡£
************************************************************************
**/
void LCD_ShowChinese12x12(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t i,j,m=0;
	uint16_t k;
	uint16_t HZnum;//ºº×ÖÊıÄ¿
	uint16_t TypefaceNum;//Ò»¸ö×Ö·ûËùÕ¼×Ö½Ú´óĞ¡
	uint16_t x0=x;
	TypefaceNum=(sizey/8+((sizey%8)?1:0))*sizey;
	                         
	HZnum=sizeof(tfont12)/sizeof(typFNT_GB12);	//Í³¼Æºº×ÖÊıÄ¿
	for(k=0;k<HZnum;k++) 
	{
		if((tfont12[k].Index[0]==*(s))&&(tfont12[k].Index[1]==*(s+1)))
		{ 	
			LCD_Address_Set(x,y,x+sizey-1,y+sizey-1);
			for(i=0;i<TypefaceNum;i++)
			{
				for(j=0;j<8;j++)
				{	
					if(!mode)//·Çµş¼Ó·½Ê½
					{
						if(tfont12[k].Msk[i]&(0x01<<j))LCD_WR_DATA(fc);
						else LCD_WR_DATA(bc);
						m++;
						if(m%sizey==0)
						{
							m=0;
							break;
						}
					}
					else//µş¼Ó·½Ê½
					{
						if(tfont12[k].Msk[i]&(0x01<<j))	LCD_DrawPoint(x,y,fc);//»­Ò»¸öµã
						x++;
						if((x-x0)==sizey)
						{
							x=x0;
							y++;
							break;
						}
					}
				}
			}
		}				  	
		continue;  //²éÕÒµ½¶ÔÓ¦µãÕó×Ö¿âÁ¢¼´ÍË³ö£¬·ÀÖ¹¶à¸öºº×ÖÖØ¸´È¡Ä£´øÀ´Ó°Ïì
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese16x16: ÔÚLCDÉÏÏÔÊ¾16x16ºº×Ö
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾ºº×ÖµÄ×óÉÏ½Ç×ø±ê
*              	s - ÒªÏÔÊ¾µÄºº×Ö£¬Ã¿¸öºº×ÖÕ¼Á½¸ö×Ö½Ú
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ºº×Ö×ÖÌå´óĞ¡£¬Ö§³Ö16x16
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾16x16ºº×Ö£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½¡£
************************************************************************
**/
void LCD_ShowChinese16x16(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t i,j,m=0;
	uint16_t k;
	uint16_t HZnum;//ºº×ÖÊıÄ¿
	uint16_t TypefaceNum;//Ò»¸ö×Ö·ûËùÕ¼×Ö½Ú´óĞ¡
	uint16_t x0=x;
  TypefaceNum=(sizey/8+((sizey%8)?1:0))*sizey;
	HZnum=sizeof(tfont16)/sizeof(typFNT_GB16);	//Í³¼Æºº×ÖÊıÄ¿
	for(k=0;k<HZnum;k++) 
	{
		if ((tfont16[k].Index[0]==*(s))&&(tfont16[k].Index[1]==*(s+1)))
		{ 	
			LCD_Address_Set(x,y,x+sizey-1,y+sizey-1);
			for(i=0;i<TypefaceNum;i++)
			{
				for(j=0;j<8;j++)
				{	
					if(!mode)//·Çµş¼Ó·½Ê½
					{
						if(tfont16[k].Msk[i]&(0x01<<j))LCD_WR_DATA(fc);
						else LCD_WR_DATA(bc);
						m++;
						if(m%sizey==0)
						{
							m=0;
							break;
						}
					}
					else//µş¼Ó·½Ê½
					{
						if(tfont16[k].Msk[i]&(0x01<<j))	LCD_DrawPoint(x,y,fc);//»­Ò»¸öµã
						x++;
						if((x-x0)==sizey)
						{
							x=x0;
							y++;
							break;
						}
					}
				}
			}
		}				  	
		continue;  //²éÕÒµ½¶ÔÓ¦µãÕó×Ö¿âÁ¢¼´ÍË³ö£¬·ÀÖ¹¶à¸öºº×ÖÖØ¸´È¡Ä£´øÀ´Ó°Ïì
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese24x24: ÔÚLCDÉÏÏÔÊ¾24x24ºº×Ö
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾ºº×ÖµÄ×óÉÏ½Ç×ø±ê
*              	s - ÒªÏÔÊ¾µÄºº×Ö£¬Ã¿¸öºº×ÖÕ¼Á½¸ö×Ö½Ú
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ºº×Ö×ÖÌå´óĞ¡£¬Ö§³Ö24x24
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾24x24ºº×Ö£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½¡£
************************************************************************
**/
void LCD_ShowChinese24x24(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t i,j,m=0;
	uint16_t k;
	uint16_t HZnum;//ºº×ÖÊıÄ¿
	uint16_t TypefaceNum;//Ò»¸ö×Ö·ûËùÕ¼×Ö½Ú´óĞ¡
	uint16_t x0=x;
	TypefaceNum=(sizey/8+((sizey%8)?1:0))*sizey;
	HZnum=sizeof(tfont24)/sizeof(typFNT_GB24);	//Í³¼Æºº×ÖÊıÄ¿
	for(k=0;k<HZnum;k++) 
	{
		if ((tfont24[k].Index[0]==*(s))&&(tfont24[k].Index[1]==*(s+1)))
		{ 	
			LCD_Address_Set(x,y,x+sizey-1,y+sizey-1);
			for(i=0;i<TypefaceNum;i++)
			{
				for(j=0;j<8;j++)
				{	
					if(!mode)//·Çµş¼Ó·½Ê½
					{
						if(tfont24[k].Msk[i]&(0x01<<j))LCD_WR_DATA(fc);
						else LCD_WR_DATA(bc);
						m++;
						if(m%sizey==0)
						{
							m=0;
							break;
						}
					}
					else//µş¼Ó·½Ê½
					{
						if(tfont24[k].Msk[i]&(0x01<<j))	LCD_DrawPoint(x,y,fc);//»­Ò»¸öµã
						x++;
						if((x-x0)==sizey)
						{
							x=x0;
							y++;
							break;
						}
					}
				}
			}
		}				  	
		continue;  //²éÕÒµ½¶ÔÓ¦µãÕó×Ö¿âÁ¢¼´ÍË³ö£¬·ÀÖ¹¶à¸öºº×ÖÖØ¸´È¡Ä£´øÀ´Ó°Ïì
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese32x32: ÔÚLCDÉÏÏÔÊ¾32x32ºº×Ö
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾ºº×ÖµÄ×óÉÏ½Ç×ø±ê
*              	s - ÒªÏÔÊ¾µÄºº×Ö£¬Ã¿¸öºº×ÖÕ¼Á½¸ö×Ö½Ú
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ºº×Ö×ÖÌå´óĞ¡£¬Ö§³Ö32x32
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾32x32ºº×Ö£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½¡£
************************************************************************
**/
void LCD_ShowChinese32x32(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t i,j,m=0;
	uint16_t k;
	uint16_t HZnum;//ºº×ÖÊıÄ¿
	uint16_t TypefaceNum;//Ò»¸ö×Ö·ûËùÕ¼×Ö½Ú´óĞ¡
	uint16_t x0=x;
	TypefaceNum=(sizey/8+((sizey%8)?1:0))*sizey;
	HZnum=sizeof(tfont32)/sizeof(typFNT_GB32);	//Í³¼Æºº×ÖÊıÄ¿
	for(k=0;k<HZnum;k++) 
	{
		if ((tfont32[k].Index[0]==*(s))&&(tfont32[k].Index[1]==*(s+1)))
		{ 	
			LCD_Address_Set(x,y,x+sizey-1,y+sizey-1);
			for(i=0;i<TypefaceNum;i++)
			{
				for(j=0;j<8;j++)
				{	
					if(!mode)//·Çµş¼Ó·½Ê½
					{
						if(tfont32[k].Msk[i]&(0x01<<j))LCD_WR_DATA(fc);
						else LCD_WR_DATA(bc);
						m++;
						if(m%sizey==0)
						{
							m=0;
							break;
						}
					}
					else//µş¼Ó·½Ê½
					{
						if(tfont32[k].Msk[i]&(0x01<<j))	LCD_DrawPoint(x,y,fc);//»­Ò»¸öµã
						x++;
						if((x-x0)==sizey)
						{
							x=x0;
							y++;
							break;
						}
					}
				}
			}
		}				  	
		continue;  //²éÕÒµ½¶ÔÓ¦µãÕó×Ö¿âÁ¢¼´ÍË³ö£¬·ÀÖ¹¶à¸öºº×ÖÖØ¸´È¡Ä£´øÀ´Ó°Ïì
	}
}
/**
************************************************************************
* @brief:      	LCD_ShowChar: ÔÚLCDÉÏÏÔÊ¾µ¥¸ö×Ö·û
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾×Ö·ûµÄ×óÉÏ½Ç×ø±ê
*              	num - ÒªÏÔÊ¾µÄ×Ö·ûµÄASCIIÂëÖµ
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡£¬Ö§³Ö12x6, 16x8, 24x12, 32x16
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾µ¥¸ö×Ö·û£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½ºÍ²»Í¬µÄ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowChar(uint16_t x,uint16_t y,uint8_t num,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t temp,sizex,t,m=0;
	uint16_t i,TypefaceNum;//Ò»¸ö×Ö·ûËùÕ¼×Ö½Ú´óĞ¡
	uint16_t x0=x;
	sizex=sizey/2;
	TypefaceNum=(sizex/8+((sizex%8)?1:0))*sizey;
	num=num-' ';    //µÃµ½Æ«ÒÆºóµÄÖµ
	LCD_Address_Set(x,y,x+sizex-1,y+sizey-1);  //ÉèÖÃ¹â±êÎ»ÖÃ 
	for(i=0;i<TypefaceNum;i++)
	{ 
		if(sizey==12)temp=ascii_1206[num][i];		       //µ÷ÓÃ6x12×ÖÌå
		else if(sizey==16)temp=ascii_1608[num][i];		 //µ÷ÓÃ8x16×ÖÌå
		else if(sizey==24)temp=ascii_2412[num][i];		 //µ÷ÓÃ12x24×ÖÌå
		else if(sizey==32)temp=ascii_3216[num][i];		 //µ÷ÓÃ16x32×ÖÌå
		else return;
		for(t=0;t<8;t++)
		{
			if(!mode)//·Çµş¼ÓÄ£Ê½
			{
				if(temp&(0x01<<t))LCD_WR_DATA(fc);
				else LCD_WR_DATA(bc);
				m++;
				if(m%sizex==0)
				{
					m=0;
					break;
				}
			}
			else//µş¼ÓÄ£Ê½
			{
				if(temp&(0x01<<t))LCD_DrawPoint(x,y,fc);//»­Ò»¸öµã
				x++;
				if((x-x0)==sizex)
				{
					x=x0;
					y++;
					break;
				}
			}
		}
	}   	 	  
}
/**
************************************************************************
* @brief:      	LCD_ShowString: ÔÚLCDÉÏÏÔÊ¾×Ö·û´®
* @param:      	x, y - ÆğÊ¼×ø±ê£¬ÏÔÊ¾×Ö·û´®µÄ×óÉÏ½Ç×ø±ê
*              	p - ÒªÏÔÊ¾µÄ×Ö·û´®£¬ÒÔ'\0'½áÎ²
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡£¬Ö§³Ö12x6, 16x8, 24x12, 32x16
*              	mode - ÏÔÊ¾Ä£Ê½£¬1±íÊ¾·´É«£¬0±íÊ¾Õı³£ÏÔÊ¾
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾×Ö·û´®£¬¿ÉÒÔÑ¡ÔñÏÔÊ¾Ä£Ê½ºÍ²»Í¬µÄ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowString(uint16_t x,uint16_t y,const uint8_t *p,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{         
	while(*p!='\0')
	{       
		LCD_ShowChar(x,y,*p,fc,bc,sizey,mode);
		x+=sizey/2;
		p++;
	}  
}
/**
************************************************************************
* @brief:      	mypow: ¼ÆËãmµÄn´Î·½
* @param:      	m - µ×Êı
*              	n - Ö¸Êı
* @retval:     	uint32_t - mµÄn´Î·½
* @details:    	¼ÆËãmµÄn´Î·½£¬·µ»Ø½á¹û¡£
************************************************************************
**/
uint32_t mypow(uint8_t m,uint8_t n)
{
	uint32_t result=1;	 
	while(n--)result*=m;
	return result;
}
/**
************************************************************************
* @brief:      	LCD_ShowIntNum: ÔÚLCDÉÏÏÔÊ¾ÕûÊıÊı×Ö
* @param:      	x - x×ø±ê
*              	y - y×ø±ê
*              	num - ÒªÏÔÊ¾µÄÕûÊı
*              	len - Êı×ÖÏÔÊ¾µÄÎ»Êı
*              	fc - ×ÖÌåÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡
* @retval:     	void·
* @details:    	ÔÚLCDÉÏÏÔÊ¾ÕûÊıÊı×Ö£¬Ö§³ÖÉèÖÃÏÔÊ¾µÄÎ»Êı¡¢×ÖÌåÑÕÉ«¡¢±³¾°ÑÕÉ«ºÍ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowIntNum(uint16_t x,uint16_t y,uint16_t num,uint8_t len,uint16_t fc,uint16_t bc,uint8_t sizey)
{         	
	uint8_t t,temp;
	uint8_t enshow=0;
	uint8_t sizex=sizey/2;
	for(t=0;t<len;t++)
	{
		temp=(num/mypow(10,len-t-1))%10;
		if(enshow==0&&t<(len-1))
		{
			if(temp==0)
			{
				LCD_ShowChar(x+t*sizex,y,' ',fc,bc,sizey,0);
				continue;
			}else enshow=1; 
		 	 
		}
	 	LCD_ShowChar(x+t*sizex,y,temp+48,fc,bc,sizey,0);
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowFloatNum: ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬Ö§³Ö¸ºÊı
* @param:      	x - x×ø±ê
*              	y - y×ø±ê
*              	num - ÒªÏÔÊ¾µÄ¸¡µãÊı
*              	len - ÕûÊıÎ»Êı
*              	decimal - Ğ¡ÊıÎ»Êı
*              	fc - ×ÖµÄÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬Ö§³ÖÉèÖÃÕûÊıÎ»Êı¡¢Ğ¡ÊıÎ»Êı¡¢×ÖÌåÑÕÉ«¡¢±³¾°ÑÕÉ«ºÍ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowFloatNum(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, uint16_t fc, uint16_t bc, uint8_t sizey)
{
		int16_t num_int;
		uint8_t t, temp, sizex;
    sizex = sizey / 2;
    num_int = num * mypow(10, decimal);

    if (num < 0)
    {
        LCD_ShowChar(x, y, '-', fc, bc, sizey, 0);
        num_int = -num_int;
        x += sizex;
        len++;
    }
    else
    {
        LCD_ShowChar(x, y, ' ', fc, bc, sizey, 0);
        num_int = num_int;
        x += sizex;
        len++;
    }

    // ÔÚ¸üĞÂÊı×ÖÊ±Ë¢ĞÂÏÔÊ¾µÄÎ»ÖÃ
    LCD_Fill(x, y, x + len * sizex + decimal + 1, y + sizey + 1, bc);

    for (t = 0; t < len; t++)
    {
        if (t == (len - decimal))
        {
            LCD_ShowChar(x + (len - decimal) * sizex, y, '.', fc, bc, sizey, 0);
            t++;
            len += 1;
        }
        temp = ((num_int / mypow(10, len - t - 1)) % 10) + '0';
        LCD_ShowChar(x + t * sizex, y, temp, fc, bc, sizey, 0);
    }
}
/**
************************************************************************
* @brief:      	LCD_ShowFloatNum1: ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬²»Ö§³Ö¸ºÊı
* @param:      	x - x×ø±ê
*              	y - y×ø±ê
*              	num - ÒªÏÔÊ¾µÄ¸¡µãÊı
*              	len - ÕûÊıÎ»Êı
*              	decimal - Ğ¡ÊıÎ»Êı
*              	fc - ×ÖµÄÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬Ö§³ÖÉèÖÃÕûÊıÎ»Êı¡¢Ğ¡ÊıÎ»Êı¡¢×ÖÌåÑÕÉ«¡¢±³¾°ÑÕÉ«ºÍ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowFloatNum1(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, uint16_t fc, uint16_t bc, uint8_t sizey)
{
		int16_t num_int;
		uint8_t t, temp, sizex;
    sizex = sizey / 2;
    num_int = num * mypow(10, decimal);


		num_int = num_int;
		x += sizex;
		len++;

    // ÔÚ¸üĞÂÊı×ÖÊ±Ë¢ĞÂÏÔÊ¾µÄÎ»ÖÃ
    LCD_Fill(x, y, x + len * sizex + decimal + 1, y + sizey + 1, bc);

    for (t = 0; t < len; t++)
    {
        if (t == (len - decimal))
        {
            LCD_ShowChar(x + (len - decimal) * sizex, y, '.', fc, bc, sizey, 0);
            t++;
            len += 1;
        }
        temp = ((num_int / mypow(10, len - t - 1)) % 10) + '0';
        LCD_ShowChar(x + t * sizex, y, temp, fc, bc, sizey, 0);
    }
}
/**
************************************************************************
* @brief:      	LCD_ShowFloatNum1: ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬²»Ö§³Ö¸ºÊı
* @param:      	x - x×ø±ê
*              	y - y×ø±ê
*              	num - ÒªÏÔÊ¾µÄ¸¡µãÊı
*              	len - ÕûÊıÎ»Êı
*              	decimal - Ğ¡ÊıÎ»Êı
*              	fc - ×ÖµÄÑÕÉ«
*              	bc - ±³¾°ÑÕÉ«
*              	sizey - ×ÖÌå´óĞ¡
* @retval:     	void
* @details:    	ÔÚLCDÉÏÏÔÊ¾¸ñÊ½»¯µÄ¸¡µãÊı£¬Ö§³ÖÉèÖÃÕûÊıÎ»Êı¡¢Ğ¡ÊıÎ»Êı¡¢×ÖÌåÑÕÉ«¡¢±³¾°ÑÕÉ«ºÍ×ÖÌå´óĞ¡¡£
************************************************************************
**/
void LCD_ShowPicture(uint16_t x,uint16_t y,uint16_t length,uint16_t width,const uint8_t pic[])
{
	uint16_t i,j;
	uint32_t k=0;
	LCD_Address_Set(x,y,x+length-1,y+width-1);
	for(i=0;i<length;i++)
	{
		for(j=0;j<width;j++)
		{
			LCD_WR_DATA8(pic[k*2]);
			LCD_WR_DATA8(pic[k*2+1]);
			k++;
		}
	}			
}
/**
************************************************************************
* @brief:      	LCD_Init: LCD³õÊ¼»¯º¯Êı
* @param:      	void
* @details:    	Ö´ĞĞLCDµÄ³õÊ¼»¯¹ı³Ì£¬°üÀ¨¸´Î»¡¢±³¹â¿ØÖÆ¡¢¼Ä´æÆ÷ÅäÖÃµÈ
* @retval:     	void
************************************************************************
**/
void LCD_Init(void)
{
	
	LCD_RES_Clr();//¸´Î»
	HAL_Delay(100);
	LCD_RES_Set();
	HAL_Delay(100);
	
	LCD_BLK_Set();//´ò¿ª±³¹â
  HAL_Delay(100);
	
	//************* Start Initial Sequence **********//
	LCD_WR_REG(0x11); //Sleep out 
	HAL_Delay(120);              //Delay 120ms 
	//************* Start Initial Sequence **********// 
	LCD_WR_REG(0x36);
	if(USE_HORIZONTAL==0)LCD_WR_DATA8(0x00);
	else if(USE_HORIZONTAL==1)LCD_WR_DATA8(0xC0);
	else if(USE_HORIZONTAL==2)LCD_WR_DATA8(0x70);
	else LCD_WR_DATA8(0xA0);

	LCD_WR_REG(0x3A);			
	LCD_WR_DATA8(0x05);

	LCD_WR_REG(0xB2);			
	LCD_WR_DATA8(0x0C);
	LCD_WR_DATA8(0x0C); 
	LCD_WR_DATA8(0x00); 
	LCD_WR_DATA8(0x33); 
	LCD_WR_DATA8(0x33); 			

	LCD_WR_REG(0xB7);			
	LCD_WR_DATA8(0x35);

	LCD_WR_REG(0xBB);			
	LCD_WR_DATA8(0x32); //Vcom=1.35V
					
	LCD_WR_REG(0xC2);
	LCD_WR_DATA8(0x01);

	LCD_WR_REG(0xC3);			
	LCD_WR_DATA8(0x15); //GVDD=4.8V  ÑÕÉ«Éî¶È
				
	LCD_WR_REG(0xC4);			
	LCD_WR_DATA8(0x20); //VDV, 0x20:0v

	LCD_WR_REG(0xC6);			
	LCD_WR_DATA8(0x0F); //0x0F:60Hz        	

	LCD_WR_REG(0xD0);			
	LCD_WR_DATA8(0xA4);
	LCD_WR_DATA8(0xA1); 

	LCD_WR_REG(0xE0);
	LCD_WR_DATA8(0xD0);   
	LCD_WR_DATA8(0x08);   
	LCD_WR_DATA8(0x0E);   
	LCD_WR_DATA8(0x09);   
	LCD_WR_DATA8(0x09);   
	LCD_WR_DATA8(0x05);   
	LCD_WR_DATA8(0x31);   
	LCD_WR_DATA8(0x33);   
	LCD_WR_DATA8(0x48);   
	LCD_WR_DATA8(0x17);   
	LCD_WR_DATA8(0x14);   
	LCD_WR_DATA8(0x15);   
	LCD_WR_DATA8(0x31);   
	LCD_WR_DATA8(0x34);   

	LCD_WR_REG(0xE1);     
	LCD_WR_DATA8(0xD0);   
	LCD_WR_DATA8(0x08);   
	LCD_WR_DATA8(0x0E);   
	LCD_WR_DATA8(0x09);   
	LCD_WR_DATA8(0x09);   
	LCD_WR_DATA8(0x15);   
	LCD_WR_DATA8(0x31);   
	LCD_WR_DATA8(0x33);   
	LCD_WR_DATA8(0x48);   
	LCD_WR_DATA8(0x17);   
	LCD_WR_DATA8(0x14);   
	LCD_WR_DATA8(0x15);   
	LCD_WR_DATA8(0x31);   
	LCD_WR_DATA8(0x34);
	LCD_WR_REG(0x21); 

	LCD_WR_REG(0x29);
}

