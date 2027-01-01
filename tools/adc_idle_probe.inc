/* Standalone bench image only. No timer start, no motor or display commands. */
static volatile struct {
    uint32_t done, error;
    struct stats {uint32_t n,sum,ss,min,max,tail;} s[4][5];
} probe;
static void record(unsigned mode,unsigned ch,unsigned raw) {
    volatile struct stats *v=&probe.s[mode][ch];
    int d=(int)raw-(ch==0||ch==3?1012:ch==2?1063:1041);
    if (!v->n || raw<v->min) v->min=raw;
    if (raw>v->max) v->max=raw;
    v->n++; v->sum+=raw; v->ss+=d*d;
    if (d>=16 || d<=-16) v->tail++;
}
static __attribute__((noreturn)) void bench(void) {
    MX_ADC1_Init(); MX_ADC2_Init(); MX_TIM1_Init();
    TIM1->BDTR=0; TIM1->CCER=0; TIM1->CR1=0;
    if (HAL_ADCEx_Calibration_Start(&hadc1)!=HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2)!=HAL_OK) goto fail;
    ADC1->CR2 |= ADC_CR2_JEXTSEL|ADC_CR2_JEXTTRIG|ADC_CR2_EXTTRIG|ADC_CR2_DMA;
    ADC2->CR2 |= ADC_CR2_JEXTTRIG;
    DMA1_Channel1->CPAR=(uint32_t)&ADC1->DR;
    DMA1_Channel1->CMAR=(uint32_t)adc_frame;
    HAL_Delay(500);
    for(unsigned k=0;k<64;k++){
        unsigned m=k%4;
        ADC1->SMPR2=(ADC1->SMPR2 & ~(7u<<15))|(m<<15);
        ADC2->SMPR2=(ADC2->SMPR2 & ~(7u<<15))|(m<<15);
        for(unsigned j=0;j<1024;j++){
            DMA1_Channel1->CCR &= ~DMA_CCR_EN;
            DMA1->IFCR=DMA_IFCR_CGIF1;
            DMA1_Channel1->CNDTR=11;
            DMA1_Channel1->CCR |= DMA_CCR_EN;
            ADC1->CR2 |= ADC_CR2_SWSTART;
            unsigned n=10000;
            while (!(DMA1->ISR & DMA_ISR_TCIF1)) if(!--n) goto fail;
            for(unsigned c=0;c<3;c++) record(m,c,adc_frame[c+2]);
            ADC1->SR=0; ADC2->SR=0;
            ADC1->CR2 |= ADC_CR2_JSWSTART;
            n=10000;
            while(!(ADC1->SR & ADC_SR_JEOC) || !(ADC2->SR & ADC_SR_JEOC))
                if(!--n) goto fail;
            record(m,3,ADC1->JDR1);record(m,4,ADC2->JDR1);
        }
        probe.done=k+1;
    }
    for(;;) {}
fail:
    probe.error=1;
    for(;;) {}
}
