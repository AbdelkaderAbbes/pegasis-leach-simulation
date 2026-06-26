#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/wifi-module.h"
#include "ns3/mobility-module.h"
#include "ns3/applications-module.h"
#include <fstream>
#include <vector>
#include <random>
#include <algorithm>
#include <limits>
#include <cmath>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("LeachSimulation");

// Energy constants (same as PEGASIS)
const double E_ELEC = 50e-9;   // 50 nJ/bit
const double E_AMP  = 100e-12; // 100 pJ/bit/m²
const double E_DA   = 5e-9;    // 5 nJ/bit for data aggregation

// ======================== LEACH CLASS ========================
class LeachEnergyProtocol : public Application
{
public:
    LeachEnergyProtocol()
        : m_running(false), m_roundNumber(0), m_nNodes(0),
          m_clusterFormationInterval(20.0), m_initialEnergy(0.5)
    {}

    void Setup(NodeContainer nodes,
               NodeContainer bs,
               NetDeviceContainer devices,
               Ipv4InterfaceContainer interfaces,
               double initialEnergy)
    {
        m_nodes       = nodes;
        m_bsNode      = bs.Get(0);
        m_devices     = devices;
        m_interfaces  = interfaces;
        m_nNodes      = nodes.GetN();
        m_bsAddress   = interfaces.GetAddress(m_nNodes);
        m_initialEnergy = initialEnergy;

        m_rng         = std::mt19937(12345);
        m_intervalDist = std::uniform_real_distribution<double>(0.8, 1.5);

        m_packetsSent.resize(m_nNodes, 0);
        m_nodeActive.resize(m_nNodes, true);
        m_isClusterHead.resize(m_nNodes, false);
        m_clusterMembers.resize(m_nNodes);
        m_nodeEnergy.resize(m_nNodes, initialEnergy);

        std::cout << "Initialized " << m_nNodes << " nodes with " << initialEnergy << " J each (custom energy tracking)\n";
    }

protected:
    virtual void StartApplication()
    {
        m_running = true;
        m_csvFile.open("leach-energy.csv");
        m_csvFile << "Time,Round,Node,RemainingEnergy,PacketsSent,IsClusterHead,IsActive,ActiveNodes\n";

        FormClusters();

        m_clusterEvent = Simulator::Schedule(Seconds(m_clusterFormationInterval),
                                            &LeachEnergyProtocol::FormClusters, this);

        Simulator::Schedule(Seconds(1.0), &LeachEnergyProtocol::SendPackets, this);
    }

    virtual void StopApplication()
    {
        m_running = false;
        if (m_clusterEvent.IsRunning()) Simulator::Cancel(m_clusterEvent);
        if (m_csvFile.is_open())
        {
            m_csvFile << "\n# Final Summary:\n";
            m_csvFile << "# Total Rounds: " << m_roundNumber << "\n";
            m_csvFile << "# Final Active Nodes: " << CountActiveNodes() << "\n";
            m_csvFile.close();
        }

        std::cout << "\n========== SIMULATION ENDED ==========\n";
        std::cout << "Protocol: LEACH (custom energy)\n";
        std::cout << "Total Rounds: " << m_roundNumber << "\n";
        std::cout << "Active Nodes Remaining: " << CountActiveNodes() << " / " << m_nNodes << "\n";
        std::cout << "Simulation stopped at: " << Simulator::Now().GetSeconds() << " seconds\n";
        std::cout << "======================================\n";
    }

private:
    void SendPackets()
    {
        if (!m_running) return;

        uint32_t activeNodes = CountActiveNodes();
        if (activeNodes < 2)
        {
            std::cout << "\n[TIME " << Simulator::Now().GetSeconds()
                      << "s] Network failed! Only " << activeNodes
                      << " node(s) remaining. Stopping.\n";
            Simulator::Stop();
            return;
        }

        m_roundNumber++;

        // Members → Cluster Head
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || m_isClusterHead[i]) continue;

            uint32_t ch = FindMyClusterHead(i);
            if (ch >= m_nNodes) continue;

            // Send data packet
            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(i), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_interfaces.GetAddress(ch), 80);
            sock->Connect(remote);
            Ptr<Packet> pkt = Create<Packet>(512);
            sock->Send(pkt);
            sock->Close();

            m_packetsSent[i]++;

            // Energy TX (member → CH)
            double dist = CalculateDistance(
                m_nodes.Get(i)->GetObject<MobilityModel>()->GetPosition(),
                m_nodes.Get(ch)->GetObject<MobilityModel>()->GetPosition()
            );
            double energyTx = (E_ELEC + E_AMP * dist * dist) * (512 * 8);
            m_nodeEnergy[i] -= energyTx;
            if (m_nodeEnergy[i] < 0) m_nodeEnergy[i] = 0;

            // Energy RX (CH receives)
            double energyRx = E_ELEC * (512 * 8);
            m_nodeEnergy[ch] -= energyRx;
            if (m_nodeEnergy[ch] < 0) m_nodeEnergy[ch] = 0;
        }

        // Data aggregation at CHs
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || !m_isClusterHead[i]) continue;

            size_t num_members = m_clusterMembers[i].size();
            double da_cost = E_DA * (512 * 8) * (num_members + 1); // +1 for own data
            m_nodeEnergy[i] -= da_cost;
            if (m_nodeEnergy[i] < 0) m_nodeEnergy[i] = 0;
        }

        // Cluster Heads → Base Station
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || !m_isClusterHead[i]) continue;

            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(i), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_bsAddress, 80);
            sock->Connect(remote);
            Ptr<Packet> pkt = Create<Packet>(512);
            sock->Send(pkt);
            sock->Close();

            m_packetsSent[i]++;

            // Energy TX (CH → BS)
            double dist = CalculateDistance(
                m_nodes.Get(i)->GetObject<MobilityModel>()->GetPosition(),
                m_bsNode->GetObject<MobilityModel>()->GetPosition()
            );
            double energyTx = (E_ELEC + E_AMP * dist * dist) * (512 * 8);
            m_nodeEnergy[i] -= energyTx;
            if (m_nodeEnergy[i] < 0) m_nodeEnergy[i] = 0;
        }

        // Progress output
        if (m_roundNumber % 100 == 0)
        {
            double totalE = 0.0;
            for (double e : m_nodeEnergy) totalE += e;
            std::cout << "[LEACH Round " << m_roundNumber << "] "
                      << "Total Energy: " << totalE << " J | "
                      << "Active: " << activeNodes << "/" << m_nNodes
                      << " | Time: " << Simulator::Now().GetSeconds() << "s\n";
        }

        // Log + check dead nodes
        activeNodes = CountActiveNodes(); // recount after possible depletions
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            double remEnergy = m_nodeEnergy[i];

            if (remEnergy <= 0.001 && m_nodeActive[i])
            {
                m_nodeActive[i] = false;
                std::cout << "[TIME " << Simulator::Now().GetSeconds()
                          << "s] ⚠️ Node " << i << " DEPLETED (was CH: "
                          << (m_isClusterHead[i]?"YES":"NO") << ") after "
                          << m_packetsSent[i] << " packets\n";
                activeNodes--;
            }

            m_csvFile << Simulator::Now().GetSeconds() << ","
                      << m_roundNumber << ","
                      << i << ","
                      << remEnergy << ","
                      << m_packetsSent[i] << ","
                      << (m_isClusterHead[i]?1:0) << ","
                      << (m_nodeActive[i]?1:0) << ","
                      << activeNodes << "\n";
        }

        double next = m_intervalDist(m_rng);
        Simulator::Schedule(Seconds(next), &LeachEnergyProtocol::SendPackets, this);
    }

    void FormClusters()
    {
        if (!m_running) return;

        // Reset
        std::fill(m_isClusterHead.begin(), m_isClusterHead.end(), false);
        for (auto& members : m_clusterMembers) members.clear();

        std::vector<uint32_t> clusterHeads;
        const double P = 0.05; // desired % of CHs

        // Probabilistic CH selection + energy awareness
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i]) continue;

            double relEnergy = m_nodeEnergy[i] / m_initialEnergy;
            double threshold = P * relEnergy;

            if (m_rng() % 10000 < threshold * 10000)   // rough uniform [0,1)
            {
                m_isClusterHead[i] = true;
                clusterHeads.push_back(i);
            }
        }

        // Guarantee at least one CH
        if (clusterHeads.empty())
        {
            uint32_t best = 0;
            double maxE = -1;
            for (uint32_t i = 0; i < m_nNodes; ++i)
            {
                if (!m_nodeActive[i]) continue;
                if (m_nodeEnergy[i] > maxE)
                {
                    maxE = m_nodeEnergy[i];
                    best = i;
                }
            }
            m_isClusterHead[best] = true;
            clusterHeads.push_back(best);
        }

        // Assign members to nearest CH
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || m_isClusterHead[i]) continue;

            double minD = std::numeric_limits<double>::max();
            uint32_t bestCH = clusterHeads[0];

            Vector pos = m_nodes.Get(i)->GetObject<MobilityModel>()->GetPosition();

            for (uint32_t ch : clusterHeads)
            {
                Vector chPos = m_nodes.Get(ch)->GetObject<MobilityModel>()->GetPosition();
                double d = CalculateDistance(pos, chPos);
                if (d < minD)
                {
                    minD = d;
                    bestCH = ch;
                }
            }

            m_clusterMembers[bestCH].push_back(i);
        }

        std::cout << "[TIME " << Simulator::Now().GetSeconds()
                  << "s] 🔄 LEACH formed " << clusterHeads.size() << " clusters\n";

        m_clusterEvent = Simulator::Schedule(Seconds(m_clusterFormationInterval),
                                            &LeachEnergyProtocol::FormClusters, this);
    }

    uint32_t FindMyClusterHead(uint32_t nodeId)
    {
        for (uint32_t ch = 0; ch < m_nNodes; ++ch)
        {
            if (!m_isClusterHead[ch]) continue;
            for (uint32_t m : m_clusterMembers[ch])
                if (m == nodeId) return ch;
        }
        return m_nNodes; // not found
    }

    uint32_t CountActiveNodes()
    {
        uint32_t cnt = 0;
        for (bool active : m_nodeActive) if (active) cnt++;
        return cnt;
    }

    double CalculateDistance(const Vector& a, const Vector& b)
    {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
    }

private:
    NodeContainer m_nodes;
    Ptr<Node> m_bsNode;
    NetDeviceContainer m_devices;
    Ipv4InterfaceContainer m_interfaces;
    Ipv4Address m_bsAddress;

    uint32_t m_roundNumber;
    uint32_t m_nNodes;
    bool m_running;
    EventId m_clusterEvent;

    std::ofstream m_csvFile;
    std::vector<uint32_t> m_packetsSent;
    std::vector<bool> m_nodeActive;
    std::vector<bool> m_isClusterHead;
    std::vector<std::vector<uint32_t>> m_clusterMembers;
    std::vector<double> m_nodeEnergy;

    double m_initialEnergy;
    double m_clusterFormationInterval;

    std::mt19937 m_rng;
    std::uniform_real_distribution<double> m_intervalDist;
};

// ======================== MAIN ========================
int main(int argc, char *argv[])
{
    std::cout << "\n========== LEACH SIMULATION (PEGASIS-style energy) ==========\n";
    std::cout << "Nodes: 100    Area: 100×100 m\n";
    std::cout << "Initial energy: 0.5 J    Packet: 512 B\n";
    std::cout << "Custom radio model (same as PEGASIS)\n";
    std::cout << "==========================================================\n\n";

    NodeContainer nodes;   nodes.Create(100);
    NodeContainer bs;      bs.Create(1);

    NodeContainer all = nodes; all.Add(bs);

    // Positions
    MobilityHelper mobility;
    mobility.SetPositionAllocator("ns3::RandomRectanglePositionAllocator",
        "X", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=100.0]"),
        "Y", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=100.0]"));
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);

    Ptr<ListPositionAllocator> bsPos = CreateObject<ListPositionAllocator>();
    bsPos->Add(Vector(50,175,0));
    mobility.SetPositionAllocator(bsPos);
    mobility.Install(bs);

    // WiFi (adhoc)
    WifiHelper wifi;
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode", StringValue("OfdmRate6Mbps"),
                                 "ControlMode", StringValue("OfdmRate6Mbps"));

    YansWifiPhyHelper wifiPhy;
    YansWifiChannelHelper wifiCh = YansWifiChannelHelper::Default();
    wifiPhy.SetChannel(wifiCh.Create());

    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");

    NetDeviceContainer devices = wifi.Install(wifiPhy, wifiMac, all);

    // IP
    InternetStackHelper stack; stack.Install(all);
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = ipv4.Assign(devices);

    // Application
    Ptr<LeachEnergyProtocol> app = CreateObject<LeachEnergyProtocol>();
    app->Setup(nodes, bs, devices, interfaces, 0.5);
    nodes.Get(0)->AddApplication(app);
    app->SetStartTime(Seconds(1.0));
    app->SetStopTime(Seconds(10000.0));

    Simulator::Stop(Seconds(10000.0));

    std::cout << "Starting simulation...\n";
    Simulator::Run();
    Simulator::Destroy();

    std::cout << "\nResults saved → leach-energy.csv\n\n";

    return 0;
}
