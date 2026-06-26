#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/wifi-module.h"
#include "ns3/mobility-module.h"
#include "ns3/energy-module.h"
#include "ns3/applications-module.h"
#include <fstream>
#include <vector>
#include <random>
#include <algorithm>
#include <limits>
#include <cmath>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("PegasisSimulation");

// Energy constants (first-order radio model)
const double E_ELEC = 50e-9;     // Electronics energy: 50 nJ/bit
const double E_AMP = 100e-12;    // Amplifier energy: 100 pJ/bit/m^2
const double E_DA = 5e-9;        // Data aggregation energy: 5 nJ/bit

// ======================== PEGASIS CLASS ========================
class PegasisEnergyProtocol : public Application
{
public:
    PegasisEnergyProtocol() : m_leaderIndex(0), m_roundNumber(0), m_nNodes(0), m_bsAddress(), m_running(false) {}
   
    void Setup(NodeContainer nodes,
               NodeContainer bs,
               NetDeviceContainer devices,
               Ipv4InterfaceContainer interfaces,
               double initialEnergy)
    {
        m_nodes = nodes;
        m_bsNode = bs.Get(0);
        m_devices = devices;
        m_interfaces = interfaces;
        m_nNodes = nodes.GetN();
        m_bsAddress = interfaces.GetAddress(m_nNodes);
        m_rng = std::mt19937(12345);
        m_intervalDist = std::uniform_real_distribution<double>(0.8, 1.5);
        m_packetsSent.resize(m_nNodes, 0);
        m_nodeActive.resize(m_nNodes, true);
       
        // Initialize our own energy tracking
        m_nodeEnergy.resize(m_nNodes, initialEnergy);
        m_initialEnergy = initialEnergy;
       
        std::cout << "Initialized " << m_nNodes << " nodes with " << initialEnergy << " J each\n";
    }
protected:
    virtual void StartApplication()
    {
        m_running = true;
        m_csvFile.open("pegasis-energy.csv");
        m_csvFile << "Time,Round,Node,RemainingEnergy,PacketsSent,IsLeader,IsActive,ActiveNodes\n";
       
        BuildChain();
        SelectLeader();
       
        m_leaderEvent = Simulator::Schedule(Seconds(5.0), &PegasisEnergyProtocol::RotateLeader, this);
        Simulator::Schedule(Seconds(1.0), &PegasisEnergyProtocol::SendPackets, this);
    }
    virtual void StopApplication()
    {
        m_running = false;
        if (m_leaderEvent.IsRunning()) Simulator::Cancel(m_leaderEvent);
        if (m_csvFile.is_open())
        {
            m_csvFile << "\n# Final Summary:\n";
            m_csvFile << "# Total Rounds: " << m_roundNumber << "\n";
            m_csvFile << "# Final Active Nodes: " << CountActiveNodes() << "\n";
            m_csvFile.close();
        }
       
        std::cout << "\n========== SIMULATION ENDED ==========\n";
        std::cout << "Protocol: PEGASIS\n";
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
                      << " node(s) remaining. Stopping simulation.\n";
            Simulator::Stop();
            return;
        }
       
        m_roundNumber++;
       
        // Find leader position in chain
        auto it = std::find(m_chain.begin(), m_chain.end(), m_leaderIndex);
        if (it == m_chain.end()) return; // Should not happen
        size_t leader_pos = it - m_chain.begin();
       
        // Left subchain transmissions (towards leader)
        for (size_t pos = 0; pos < leader_pos; ++pos)
        {
            uint32_t sender = m_chain[pos];
            uint32_t receiver = m_chain[pos + 1];
           
            if (!m_nodeActive[sender] || !m_nodeActive[receiver]) continue;
           
            // Send packet
            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(sender), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_interfaces.GetAddress(receiver), 80);
            sock->Connect(remote);
           
            const uint32_t pktSize = 512;
            Ptr<Packet> packet = Create<Packet>(pktSize);
            sock->Send(packet);
            sock->Close();
           
            m_packetsSent[sender]++;
           
            // TX energy
            Vector senderPos = m_nodes.Get(sender)->GetObject<MobilityModel>()->GetPosition();
            Vector receiverPos = m_nodes.Get(receiver)->GetObject<MobilityModel>()->GetPosition();
            double distance = CalculateDistance(senderPos, receiverPos);
            double energyTx = (E_ELEC + E_AMP * distance * distance) * (pktSize * 8);
            m_nodeEnergy[sender] -= energyTx;
            if (m_nodeEnergy[sender] < 0) m_nodeEnergy[sender] = 0;
           
            // RX energy
            double energyRx = E_ELEC * (pktSize * 8);
            m_nodeEnergy[receiver] -= energyRx;
            if (m_nodeEnergy[receiver] < 0) m_nodeEnergy[receiver] = 0;
           
            // DA energy at receiver
            double da_cost = E_DA * (pktSize * 8);
            m_nodeEnergy[receiver] -= da_cost;
            if (m_nodeEnergy[receiver] < 0) m_nodeEnergy[receiver] = 0;
        }
       
        // Right subchain transmissions (towards leader, reverse direction)
        if (leader_pos + 1 < m_chain.size())
        {
            for (size_t pos = m_chain.size() - 1; pos > leader_pos; --pos)
            {
                uint32_t sender = m_chain[pos];
                uint32_t receiver = m_chain[pos - 1];
               
                if (!m_nodeActive[sender] || !m_nodeActive[receiver]) continue;
               
                // Send packet
                Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(sender), TypeId::LookupByName("ns3::UdpSocketFactory"));
                InetSocketAddress remote(m_interfaces.GetAddress(receiver), 80);
                sock->Connect(remote);
               
                const uint32_t pktSize = 512;
                Ptr<Packet> packet = Create<Packet>(pktSize);
                sock->Send(packet);
                sock->Close();
               
                m_packetsSent[sender]++;
               
                // TX energy
                Vector senderPos = m_nodes.Get(sender)->GetObject<MobilityModel>()->GetPosition();
                Vector receiverPos = m_nodes.Get(receiver)->GetObject<MobilityModel>()->GetPosition();
                double distance = CalculateDistance(senderPos, receiverPos);
                double energyTx = (E_ELEC + E_AMP * distance * distance) * (pktSize * 8);
                m_nodeEnergy[sender] -= energyTx;
                if (m_nodeEnergy[sender] < 0) m_nodeEnergy[sender] = 0;
               
                // RX energy
                double energyRx = E_ELEC * (pktSize * 8);
                m_nodeEnergy[receiver] -= energyRx;
                if (m_nodeEnergy[receiver] < 0) m_nodeEnergy[receiver] = 0;
               
                // DA energy at receiver
                double da_cost = E_DA * (pktSize * 8);
                m_nodeEnergy[receiver] -= da_cost;
                if (m_nodeEnergy[receiver] < 0) m_nodeEnergy[receiver] = 0;
            }
        }
       
        // Leader sends to BS
        uint32_t leader = m_leaderIndex;
        if (m_nodeActive[leader])
        {
            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(leader), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_bsAddress, 80);
            sock->Connect(remote);
           
            const uint32_t pktSize = 512;
            Ptr<Packet> packet = Create<Packet>(pktSize);
            sock->Send(packet);
            sock->Close();
           
            m_packetsSent[leader]++;
           
            // TX energy to BS
            Vector leaderPos = m_nodes.Get(leader)->GetObject<MobilityModel>()->GetPosition();
            Vector bsPos = m_bsNode->GetObject<MobilityModel>()->GetPosition();
            double distance = CalculateDistance(leaderPos, bsPos);
           
            double energyTx = (E_ELEC + E_AMP * distance * distance) * (pktSize * 8);
            m_nodeEnergy[leader] -= energyTx;
            if (m_nodeEnergy[leader] < 0) m_nodeEnergy[leader] = 0;
        }
       
        // Print progress every 100 rounds
        if (m_roundNumber % 100 == 0)
        {
            double totalEnergy = 0;
            for (uint32_t i = 0; i < m_nNodes; ++i)
            {
                totalEnergy += m_nodeEnergy[i];
            }
            std::cout << "[PEGASIS Round " << m_roundNumber << "] Total Energy: "
                      << totalEnergy << " J | Active: " << activeNodes
                      << "/" << m_nNodes << " | Time: " << Simulator::Now().GetSeconds() << "s\n";
        }
       
        // Log energy and check for dead nodes
        activeNodes = CountActiveNodes();
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            double remainingEnergy = m_nodeEnergy[i];
           
            if (remainingEnergy <= 0.001 && m_nodeActive[i])
            {
                m_nodeActive[i] = false;
                std::cout << "[TIME " << Simulator::Now().GetSeconds()
                          << "s] ⚠️ Node " << i << " DEPLETED (was leader: "
                          << (i == m_leaderIndex ? "YES" : "NO") << ") after "
                          << m_packetsSent[i] << " packets\n";
                activeNodes--;
            }
           
            m_csvFile << Simulator::Now().GetSeconds() << ","
                      << m_roundNumber << ","
                      << i << ","
                      << remainingEnergy << ","
                      << m_packetsSent[i] << ","
                      << (i == m_leaderIndex ? 1 : 0) << ","
                      << (m_nodeActive[i] ? 1 : 0) << ","
                      << activeNodes << "\n";
        }
       
        double interval = m_intervalDist(m_rng);
        Simulator::Schedule(Seconds(interval), &PegasisEnergyProtocol::SendPackets, this);
    }
    void RotateLeader()
    {
        if (!m_running) return;
       
        if (m_roundNumber % 10 == 0)
        {
            BuildChain();
        }
       
        SelectLeader();
        m_leaderEvent = Simulator::Schedule(Seconds(5.0), &PegasisEnergyProtocol::RotateLeader, this);
    }
    void SelectLeader()
    {
        if (CountActiveNodes() == 0 || m_chain.empty()) return;
       
        uint32_t startPos = m_roundNumber % m_chain.size();
        uint32_t attempts = 0;
       
        while (attempts < m_chain.size())
        {
            uint32_t pos = (startPos + attempts) % m_chain.size();
            if (m_nodeActive[m_chain[pos]])
            {
                m_leaderIndex = m_chain[pos];
                return;
            }
            attempts++;
        }
    }
    void BuildChain()
    {
        m_chain.clear();
        std::vector<bool> used(m_nNodes, false);
        std::vector<std::pair<double, uint32_t>> dists;
        Vector bsPos = m_bsNode->GetObject<MobilityModel>()->GetPosition();
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i]) continue;
            Vector pos = m_nodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
            double d = CalculateDistance(pos, bsPos);
            dists.push_back({d, i});
        }
        if (dists.empty()) return;
        std::sort(dists.rbegin(), dists.rend());
        uint32_t start = dists[0].second;
        m_chain.push_back(start);
        used[start] = true;
        uint32_t current = start;
        size_t activeSize = dists.size();
        for (size_t count = 1; count < activeSize; ++count)
        {
            double minD = std::numeric_limits<double>::max();
            int32_t next = -1;
            Vector curPos = m_nodes.Get(current)->GetObject<MobilityModel>()->GetPosition();
            for (uint32_t j = 0; j < m_nNodes; ++j)
            {
                if (used[j] || !m_nodeActive[j]) continue;
                Vector pos = m_nodes.Get(j)->GetObject<MobilityModel>()->GetPosition();
                double d = CalculateDistance(curPos, pos);
                if (d < minD)
                {
                    minD = d;
                    next = j;
                }
            }
            if (next == -1) break;
            m_chain.push_back(next);
            used[next] = true;
            current = next;
        }
    }
    uint32_t CountActiveNodes()
    {
        uint32_t count = 0;
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (m_nodeActive[i]) count++;
        }
        return count;
    }

private:
    NodeContainer m_nodes;
    Ptr<Node> m_bsNode;
    NetDeviceContainer m_devices;
    Ipv4InterfaceContainer m_interfaces;
    uint32_t m_leaderIndex;
    uint32_t m_roundNumber;
    uint32_t m_nNodes;
    Ipv4Address m_bsAddress;
    bool m_running;
    EventId m_leaderEvent;
    std::ofstream m_csvFile;
    std::vector<uint32_t> m_packetsSent;
    std::vector<bool> m_nodeActive;
    std::vector<uint32_t> m_chain;
    std::vector<double> m_nodeEnergy;  // Our own energy tracking!
    double m_initialEnergy;
    std::mt19937 m_rng;
    std::uniform_real_distribution<double> m_intervalDist;
};

// ======================== MAIN SIMULATION ========================
int main(int argc, char *argv[])
{
    std::cout << "\n========== PEGASIS SIMULATION ==========\n";
    std::cout << "Number of Nodes: 100\n";
    std::cout << "Simulation Area: 100m × 100m\n";
    std::cout << "Initial Energy per Node: 0.5J\n";
    std::cout << "Data Packet Size: 512 bytes\n";
    std::cout << "Energy Model: Custom distance-based\n";
    std::cout << "========================================\n\n";
   
    NodeContainer nodes;
    nodes.Create(100);
   
    NodeContainer bs;
    bs.Create(1);
   
    NodeContainer allNodes;
    allNodes.Add(nodes);
    allNodes.Add(bs);
   
    MobilityHelper mobility;
    mobility.SetPositionAllocator("ns3::RandomRectanglePositionAllocator",
                                  "X", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=100.0]"),
                                  "Y", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=100.0]"));
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);
   
    Ptr<ListPositionAllocator> positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(50.0, 175.0, 0.0));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(bs);
   
    WifiHelper wifi;
    wifi.SetRemoteStationManager(
        "ns3::ConstantRateWifiManager",
        "DataMode", StringValue("OfdmRate6Mbps"),
        "ControlMode", StringValue("OfdmRate6Mbps")
    );
   
    YansWifiPhyHelper wifiPhy;
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel",
                                   "Exponent", DoubleValue(3.0),
                                   "ReferenceDistance", DoubleValue(1.0),
                                   "ReferenceLoss", DoubleValue(46.6777));
    wifiPhy.SetChannel(wifiChannel.Create());
   
    wifiPhy.Set("TxPowerStart", DoubleValue(10.0));
    wifiPhy.Set("TxPowerEnd", DoubleValue(10.0));
    wifiPhy.Set("RxSensitivity", DoubleValue(-85.0));
   
    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");
   
    NetDeviceContainer devices = wifi.Install(wifiPhy, wifiMac, allNodes);
   
    InternetStackHelper stack;
    stack.Install(allNodes);
   
    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = address.Assign(devices);
   
    // PEGASIS application with custom energy tracking (0.5J per node)
    Ptr<PegasisEnergyProtocol> app = CreateObject<PegasisEnergyProtocol>();
    app->Setup(nodes, bs, devices, interfaces, 0.5);  // 0.5 Joules
    nodes.Get(0)->AddApplication(app);
    app->SetStartTime(Seconds(1.0));
    app->SetStopTime(Seconds(10000.0));
   
    Simulator::Stop(Seconds(10000.0));
   
    std::cout << "Starting PEGASIS simulation...\n";
    std::cout << "Energy WILL decrease - using custom energy tracking!\n\n";
   
    Simulator::Run();
    Simulator::Destroy();
   
    std::cout << "\n✅ Results saved to: pegasis-energy.csv\n\n";
   
    return 0;
}
