#include "CanHub.h"
#include "NodeTmc2209.h"

#include <stdio.h>
#include <math.h>


static void printUuid(const uint8_t uuid[6])
{
    for (int i = 0; i < 6; i++) printf("%02x", uuid[i]);
}


void CanHub::printTmc(const canNodeEntry_t* n, int i)
{
    char name[6];
    printf("TMC2209 %s %s", canPinName(n->modules[i][1], name), tmcStatusText(n->tmcStatus[i]));
    if (n->tmcStatus[i] == TMC_STATUS_OK) printf(", version 0x%02x", n->tmcVersion[i]);
}


void CanHub::printAccel(const canNodeEntry_t* n)
{
    char name[6];
    printf("ADXL345 %s %s", canPinName(n->modules[n->accelModule][1], name), accelStatusText(n->accelStatus));
    if (n->accelStatus == ACCEL_STATUS_MISSING) printf(", device ID 0x%02x", n->accelId);
    if (n->accelStatus == ACCEL_STATUS_OK && n->accelValid)
    {
        printf(", %d %d %d mm/s^2", (int)n->accel[0], (int)n->accel[1], (int)n->accel[2]);
    }
    if (n->accelOverruns) printf(", %lu frame(s) with lost samples", (unsigned long)n->accelOverruns);
    if (n->hasImpact)
    {
        int t = (int)lrintf(n->impactThreshold * 10.0f);
        printf(", impact bit remora.input.%02d at %d.%d g, %u impact(s)", n->impactBit, t / 10, t % 10,
               n->impactCount);
        if (n->impactCount)
        {
            int p = (int)lrintf(n->impactLastPeak * 10.0f);
            printf(", last %d.%d g", p / 10, p % 10);
        }
    }
}


// the pin a rejected module is about: the node reports it (a stepgen has three)
static uint8_t errorPin(const canNodeEntry_t* n)
{
    switch (n->cfgErrStatus)
    {
        case CFG_ERR_PIN: case CFG_ERR_RESERVED: case CFG_ERR_PIN_USED: return n->cfgErrDetail;
    }
    return n->modules[n->cfgErrIndex - 1][1];
}


void CanHub::bootReport()
{
    int online = 0;
    for (int i = 0; i < this->nodeCount; i++) if (this->nodes[i].alive) online++;

    printf("\nCAN network at boot: %d of %d configured node(s) online\n", online, this->nodeCount);

    char name[6];
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        printf("  node %-2d ", n->node);
        printUuid(n->uuid);
        printf("  %-10s %-9s ", n->comment, n->mandatory ? "mandatory" : "optional");

        if (!n->alive) printf("MISSING\n");
        else if (n->cfgState == CFG_STATE_DONE)
        {
            printf("online, configured, %d module(s)", n->moduleCount);
            for (int k = 0; k < n->jointCount; k++) printf("%s%d", k ? ", " : ", joint(s) ", n->jointNum[k]);
            printf("\n");
            for (int k = 0; k < n->moduleCount; k++)
            {
                if (n->modules[k][0] != MODULE_TMC2209) continue;
                printf("           ");
                this->printTmc(n, k);
                printf("\n");
            }
            for (int k = 0; k < n->analogCount; k++)
            {
                printf("           thermistor PV[%d]: ", n->analogPv[k]);
                if (!n->analogValid) printf("no reading yet\n");
                else if (n->temperature[k] == CAN_TEMP_ERROR) printf("SENSOR ERROR (open / shorted), ADC %u\n", n->analogRaw[k]);
                else printf("%d.%d C, ADC %u\n", (int)n->temperature[k], (int)(n->temperature[k] * 10.0f) % 10, n->analogRaw[k]);
            }
            if (n->hasAccel)
            {
                printf("           ");
                this->printAccel(n);
                printf("\n");
            }
        }
        else if (n->cfgState == CFG_STATE_FAILED)
        {
            printf("online, configuration REJECTED");
            if (n->cfgErrIndex >= 1 && n->cfgErrIndex <= n->moduleCount)
            {
                printf(", module %d (%s)", n->cfgErrIndex, canPinName(errorPin(n), name));
            }
            printf(": %s\n", canConfigError(n->cfgErrStatus));
        }
        else printf("online, configuring\n");

        // summarised here, later changes are printed by report()
        n->reported = false;
        n->cfgReport = CFG_REPORT_NONE;
        n->tmcReport = 0;
        n->accelReport = false;
        n->impactReport = false;
    }

    for (int i = 0; i < CAN_UNKNOWN_MAX; i++)
    {
        canUnknownEntry_t* u = &this->unknown[i];
        if (!u->used) continue;
        u->printed = true;
        printf("  unknown ");
        printUuid(u->uuid);
        printf("  not in config.txt, add it to \"CAN\" \"Nodes\"\n");
    }
    this->unknownNew = false;

    if (this->statusBit >= 0)
    {
        printf("  status bit remora.input.%02d = %s\n", this->statusBit,
               this->networkOk() ? "1, all mandatory nodes running" : "0, mandatory node(s) missing: LinuxCNC stays in E-stop");
    }
    else if (this->nodeCount)
    {
        printf("  no \"Status Bit\" in \"CAN\": LinuxCNC does NOT see a missing or lost node\n");
    }
    this->can->printStatus();
    printf("\n");
}


void CanHub::report()
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (!n->reported) continue;
        n->reported = false;

        printf("CAN: node %d (%s) %s", n->node, n->comment, n->alive ? "online" : "LOST");
        if (n->alive) printf(", state %d, errors %d", n->state, n->errors);
        else if (n->mandatory && this->statusBit >= 0) printf(", mandatory: status bit 0, E-stop");
        printf("\n");
    }

    char name[6];
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        uint8_t what = n->cfgReport;
        n->cfgReport = CFG_REPORT_NONE;

        switch (what)
        {
            case CFG_REPORT_DONE:
                printf("CAN: node %d (%s) configured, %d module(s), running\n", n->node, n->comment, n->moduleCount);
                break;

            case CFG_REPORT_REJECTED:
                printf("CAN: node %d (%s) rejected its configuration", n->node, n->comment);
                if (n->cfgErrIndex >= 1 && n->cfgErrIndex <= n->moduleCount)
                {
                    printf(", module %d (%s)", n->cfgErrIndex, canPinName(errorPin(n), name));
                }
                printf(": %s\n", canConfigError(n->cfgErrStatus));
                break;

            case CFG_REPORT_TIMEOUT:
                printf("CAN: node %d (%s) does not answer the configuration, retrying\n", n->node, n->comment);
                break;
        }

        for (int k = 0; n->tmcReport && k < n->moduleCount; k++)
        {
            if (!(n->tmcReport & (1u << k))) continue;
            n->tmcReport &= (uint16_t)~(1u << k);
            printf("CAN: node %d (%s) ", n->node, n->comment);
            this->printTmc(n, k);
            printf("\n");
        }

        if (n->impactReport)
        {
            n->impactReport = false;
            int p = (int)lrintf(n->impactLastPeak * 10.0f);
            printf("CAN: node %d (%s) IMPACT %u, %d.%d g, LinuxCNC input bit %d\n", n->node, n->comment,
                   n->impactCount, p / 10, p % 10, n->impactBit);
        }
        if (n->accelReport)
        {
            n->accelReport = false;
            printf("CAN: node %d (%s) ", n->node, n->comment);
            this->printAccel(n);
            printf("\n");
        }
    }

    // nodes on the bus without an entry in config.txt, once each (the boot summary lists them all)
    if (this->unknownNew)
    {
        this->unknownNew = false;

        for (int i = 0; i < CAN_UNKNOWN_MAX; i++)
        {
            if (!this->unknown[i].used || this->unknown[i].printed) continue;
            this->unknown[i].printed = true;
            printf("CAN: unknown node UUID ");
            printUuid(this->unknown[i].uuid);
            printf(" on the bus, add it to \"CAN\" \"Nodes\" in config.txt\n");
        }
    }
}
